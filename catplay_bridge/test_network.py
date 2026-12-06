import socket,threading,unittest
from catplay_bridge.network import receive,send,validate
class NetworkTests(unittest.TestCase):
    def test_real_socket(self):
        listener=socket.socket();listener.bind(('127.0.0.1',0));listener.listen()
        payload={'seq':1,'action':2}
        def peer():
            conn,_=listener.accept()
            with conn:
                with conn.makefile('rb') as stream:
                    data=receive(stream);send(conn,{'ack':data['seq']})
        thread=threading.Thread(target=peer);thread.start()
        with socket.create_connection(listener.getsockname(),timeout=2) as client:
            send(client,payload)
            with client.makefile('rb') as stream:self.assertEqual(receive(stream),{'ack':1})
        thread.join(2);listener.close();self.assertFalse(thread.is_alive())
    def test_reject(self):
        for p in [{'seq':1,'action':99},{'seq':0,'action':2},{'seq':1,'action':'2'}]:
            with self.assertRaises(ValueError):validate(p,0)
        self.assertEqual(validate({'seq':1,'action':2},0),1)
if __name__=='__main__':unittest.main()
