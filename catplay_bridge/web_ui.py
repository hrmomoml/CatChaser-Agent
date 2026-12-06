"""Local dashboard. HTTP threads queue commands; only owner thread acts."""
import atexit,copy,json,queue,threading,random
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from pathlib import Path
from .core import GROUPS
MIME={'.js':'application/javascript; charset=utf-8','.png':'image/png','.json':'application/json; charset=utf-8','.bin':'application/octet-stream'}
def _asset_root():
 here=Path(__file__).parent
 for candidate in (here/'web_assets',here/'.local'/'web_assets'):
  if candidate.is_dir():return candidate.resolve()
 return None

class WebUI:
 def __init__(self,port=8765):
  self.queue=queue.Queue(maxsize=100);self.lock=threading.Lock();self.state={'amps':[0]*20,'active':None,'phase':'waiting','action':None,'count':0,'zones':dict.fromkeys('ABCDE',0),'log':[],'preemptions':0,'completed':0}
  owner=self
  class Handler(BaseHTTPRequestHandler):
   def reply(self,code,data,kind='application/json'):
    body=data if isinstance(data,bytes) else json.dumps(data,ensure_ascii=False).encode()
    self.send_response(code);self.send_header('Content-Type',kind);self.send_header('Content-Length',str(len(body)));self.send_header('Cache-Control','no-store');self.end_headers();self.wfile.write(body)
   def do_GET(self):
    clean=self.path.split('?',1)[0]
    if clean=='/':return self.reply(200,Path(__file__).with_name('cat_smart.html').read_bytes(),'text/html; charset=utf-8')
    if clean in ('/three.min.js','/tex_albedo.png','/tex_roughness.png') or clean.startswith('/parts/'):
     root=_asset_root()
     if root is not None:
      target=(root/clean.lstrip('/')).resolve()
      if root in target.parents and target.is_file() and target.suffix in MIME:
       return self.reply(200,target.read_bytes(),MIME[target.suffix])
     return self.reply(404,{'error':'Asset not found'})
    with owner.lock:state=copy.deepcopy(owner.state)
    if clean=='/status':return self.reply(200,state)
    if clean=='/events':return self.reply(200,('retry: 500\ndata: '+json.dumps(state)+'\n\n').encode(),'text/event-stream')
    self.reply(404,{'error':'Unknown route'})
   def do_POST(self):
    try:
     origin=self.headers.get('Origin')
     if origin and origin!='http://'+self.headers['Host']:raise ValueError('Cross-origin request rejected')
     length=int(self.headers.get('Content-Length','0'))
     if not 0<length<=2048:raise ValueError('Invalid request length')
     data=json.loads(self.rfile.read(length))
     if self.path=='/api/test_touch':
      sensor=data['sensor'];double=data.get('double',False)
      if type(sensor)!=int or sensor not in range(1,21) or type(double)!=bool:raise ValueError('Invalid touch')
     elif self.path=='/api/config':
      if set(data)!={'threshold','double_window'}:raise ValueError('Both settings required')
      if not 1<=float(data['threshold'])<=10000 or not .08<float(data['double_window'])<=3:raise ValueError('Settings outside range')
     else:return self.reply(404,{'error':'Unknown route'})
     owner.queue.put_nowait((self.path,data));self.reply(202,{'status':'queued'})
    except (ValueError,KeyError,TypeError,queue.Full) as error:self.reply(400,{'error':str(error)})
  self.server=ThreadingHTTPServer(('127.0.0.1',port),Handler);self.server.daemon_threads=True
  threading.Thread(target=self.server.serve_forever,daemon=True).start();atexit.register(self.close)
 def close(self):self.server.shutdown();self.server.server_close()
 def observe(self,sensor,action,result):
  zone=next('ABCDE'[i] for i,ids in enumerate(GROUPS.values()) if sensor in ids)
  with self.lock:
   self.state['count']+=1;self.state['zones'][zone]+=1
   self.state['log']=([f'Zone {zone} / {sensor} -> {action}: {result}']+self.state['log'])[:12]
 def pump(self,detector,run,status):
  while not self.queue.empty():
   path,data=self.queue.get_nowait()
   if path=='/api/config':
    detector.threshold=float(data['threshold']);detector.double_window=float(data['double_window']);detector.pending=None;detector.ui_revision=getattr(detector,"ui_revision",0)+1
   else:
    sensor=data['sensor'];action=next(a for a,ids in GROUPS.items() if sensor in ids)
    if data.get('double'):action=random.choice((5,6,9))
    result=run(action,sensor=sensor)
    self.observe(sensor,action,result)
  state=status() if callable(status) else status
  with self.lock:self.state.update(amps=list(getattr(detector,'amps',[0]*20)),active=None if detector.active is None else detector.active+1,threshold=detector.threshold,double_window=detector.double_window,**state)
