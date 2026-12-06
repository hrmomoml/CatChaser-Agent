"""X5 single-client server. Explicit hardware opt-in required for real ROS output."""
import argparse,os,socket
from pathlib import Path
from .choreographer import RosRunner,add_arguments
from .network import receive,send,validate
from .udp_server import Runner

def main():
    p=argparse.ArgumentParser();p.add_argument('--bind',default='192.168.127.10');p.add_argument('--port',type=int,default=8766);p.add_argument('--actions-dir',required=True,type=Path);p.add_argument('--enable-hardware',action='store_true');p.add_argument('--mock',action='store_true')
    add_arguments(p)
    p.add_argument("--preempt",action="store_true")
    args=p.parse_args()
    if args.enable_hardware==args.mock:p.error('Choose --mock or --enable-hardware explicitly')
    if os.name!='posix':p.error('Server requires Linux (ROS2 / original fcntl runner)')
    runner=Runner(args.actions_dir,'enable-hardware' if args.enable_hardware else 'mock',preempt=args.preempt)
    with RosRunner(runner,args) as runner:
        with socket.socket() as listener:
            listener.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1);listener.bind((args.bind,args.port));listener.listen(1)
            print(f'Listening {listener.getsockname()}; one client session; no queued actions',flush=True)
            conn,peer=listener.accept();print(f'Connected {peer}',flush=True);conn.settimeout(3)
            try:
                with conn,conn.makefile('rb') as stream:
                    last=0
                    while True:
                        message=receive(stream);last=validate(message,last);action=message.get('action');status='heartbeat'
                        runner.status()
                        if action is not None:status=runner.run(action)
                        send(conn,{'ack':last,'status':status})
            finally:runner.stop()
if __name__=='__main__':main()
