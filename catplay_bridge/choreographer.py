"""Joy arbitration and bounded walk/settle/arm sequencing. No simulated ROS."""
import math,threading,time
from .core import ACTIONS

class Choreographer:
    def __init__(self,mode,publish,start,release,speed=.08,walk_seconds=2.,settle_seconds=1.,deadzone=.15,joy_timeout=.5,rb=5,axes=(0,1,3,4)):
        if mode not in ('hybrid','auto'):raise ValueError('Invalid mode')
        if not all(math.isfinite(v) for v in (speed,walk_seconds,settle_seconds,deadzone,joy_timeout)):raise ValueError('Nonfinite setting')
        if not 0<abs(speed)<=.15 or not 0<walk_seconds<=5 or not .2<=settle_seconds<=10 or not 0<deadzone<1 or not 0<joy_timeout<=2:raise ValueError('Settings outside conservative limits')
        if rb<0 or not axes or min(axes)<0:raise ValueError('Invalid joy mapping')
        self.mode=mode;self.publish=publish;self.start=start;self.release=release
        self.speed=speed;self.walk_seconds=walk_seconds;self.settle_seconds=settle_seconds;self.deadzone=deadzone;self.joy_timeout=joy_timeout;self.rb=rb;self.axes=axes
        self.last_joy=None;self.active=True;self.rb_down=False;self.phase='idle';self.action=None;self.last_time=None
    def joy(self,axes,buttons,now):
        if len(axes)<=max(self.axes) or len(buttons)<=self.rb or not all(math.isfinite(v) for v in axes):raise ValueError('Invalid /joy mapping or data')
        if self.last_joy is not None and now<self.last_joy:raise ValueError('Joy clock reversed')
        self.last_joy=now;self.active=any(abs(axes[i])>self.deadzone for i in self.axes);self.rb_down=bool(buttons[self.rb])
        if self.rb_down or (self.mode=='hybrid' and self.active and self.phase!='idle'):self.stop()
    def run(self,action,now):
        if type(action)!=int or action not in ACTIONS:raise ValueError('Invalid action')
        if self.mode=='hybrid' and (self.last_joy is None or now-self.last_joy>self.joy_timeout or self.active or self.rb_down):return 'joy_rejected'
        if self.phase!='idle':return 'busy'
        if self.rb_down:return 'joy_rejected'
        self.action=action
        if self.mode=='hybrid':
            result=self.start(action);self.phase='arm';return result
        self.phase='walk';self.deadline=now+self.walk_seconds;self.publish(self.speed)
        return 'walking'
    def tick(self,now,arm_running):
        if not math.isfinite(now) or (self.last_time is not None and now<self.last_time):raise ValueError('Clock reversed')
        self.last_time=now
        if self.mode=='hybrid':
            if self.phase!='idle' and (self.last_joy is None or now-self.last_joy>self.joy_timeout):self.stop()
        elif self.phase=='walk':
            if now>=self.deadline:self.publish(0.);self.phase='settle';self.deadline=now+self.settle_seconds
            else:self.publish(self.speed)
        elif self.phase=='settle':
            self.publish(0.)
            if now>=self.deadline:self.start(self.action);self.phase='arm'
        elif self.phase=='arm':self.publish(0.)
        if self.phase=='arm' and not arm_running and self.mode=='hybrid':self.phase='idle';self.action=None
    def stop(self):
        self.phase='idle';self.action=None
        try:self.publish(0.)
        finally:return_value=self.release()
        return return_value

class RosRunner:
    """Background ROS executor, serialized with network calls; errors re-raised."""
    def __init__(self,runner,args):
        import rclpy
        from geometry_msgs.msg import Twist
        from sensor_msgs.msg import Joy
        from rclpy.qos import qos_profile_sensor_data
        self.ros=rclpy;self.runner=runner;self.lock=threading.RLock();self.failure=None;self.done=threading.Event()
        rclpy.init(args=[]);self.node=rclpy.create_node('catplay_choreographer')
        topic='/catplay_mock/cmd_vel' if args.mock else '/cmd_vel'
        self.publisher=self.node.create_publisher(Twist,topic,10)
        print(f'Choreographer {args.mode}: velocity topic {topic}',flush=True)
        def publish(v):
            msg=Twist();msg.linear.x=float(v);self.publisher.publish(msg)
        self.control=Choreographer(args.mode,publish,runner.run,runner.stop,args.walk_speed,args.walk_seconds,args.settle_seconds,rb=args.rb_button,axes=tuple(args.stick_axes))
        def joy(msg):
            with self.lock:self.control.joy(msg.axes,msg.buttons,time.monotonic())
        self.node.create_subscription(Joy,'/joy',joy,qos_profile_sensor_data)
        def tick():
            with self.lock:
                running=self.runner.status()['running']
                if self.control.phase=='arm' and not running:self.control.phase='idle';self.control.action=None
                self.control.tick(time.monotonic(),running)
        self.node.create_timer(.05,tick)
        self.thread=threading.Thread(target=self.spin,name='catplay-ros',daemon=True);self.thread.start()
    def spin(self):
        try:
            while not self.done.is_set():self.ros.spin_once(self.node,timeout_sec=.05)
        except BaseException as error:
            with self.lock:
                self.failure=error
                try:self.control.stop()
                except BaseException as cleanup:
                    self.failure=RuntimeError(f'ROS failure {error!r}; stop failure {cleanup!r}')
                    self.failure.__cause__=cleanup
    def check(self):
        if self.failure is not None:raise RuntimeError('ROS choreographer failed') from self.failure
    def run(self,action):
        with self.lock:
            self.check()
            try:return self.control.run(action,time.monotonic())
            except BaseException:
                self.control.stop();raise
    def status(self):
        with self.lock:
            self.check();state=self.runner.status();state.update(phase=self.control.phase,choreography_mode=self.control.mode)
            state['running']=state['running'] or self.control.phase!='idle';return state
    def stop(self):
        with self.lock:return self.control.stop()
    def __enter__(self):return self
    def __exit__(self,*exc):self.close()
    def close(self):
        self.done.set();self.thread.join(timeout=10)
        try:
            if self.thread.is_alive():raise RuntimeError('ROS thread did not stop')
            self.stop()
        finally:self.node.destroy_node();self.ros.shutdown()

def add_arguments(parser):
    parser.add_argument('--mode',choices=('hybrid','auto'),default='hybrid')
    parser.add_argument('--walk-speed',type=float,default=.08)
    parser.add_argument('--walk-seconds',type=float,default=2.)
    parser.add_argument('--settle-seconds',type=float,default=1.)
    parser.add_argument('--rb-button',type=int,default=5)
    parser.add_argument('--stick-axes',type=int,nargs='+',default=[0,1,3,4])
