"""Bounded newline JSON protocol. No reconnect/replay after delivery."""
import json
from .core import ACTIONS

def receive(stream):
    line=stream.readline(4097)
    if not line:raise EOFError('Peer disconnected')
    if len(line)>4096 or not line.endswith(b'\n'):raise ValueError('Oversized/incomplete message')
    value=json.loads(line)
    if not isinstance(value,dict):raise ValueError('Expected JSON object')
    return value

def send(sock,message):sock.sendall(json.dumps(message,allow_nan=False).encode()+b'\n')

def validate(message,last):
    seq=message.get('seq');action=message.get('action')
    if type(seq) is not int or seq!=last+1:raise ValueError('Invalid sequence')
    if action is not None and (type(action) is not int or action not in ACTIONS):raise ValueError('Invalid action')
    return seq
