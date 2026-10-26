"""Loopback HTTP transport. Simulator access happens only in the GUI thread."""
import base64
import json
import queue
import threading
import time
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2


class RemoteServer:
    def __init__(self, port=8765, watchdog=2.0):
        self.pending = queue.Queue(maxsize=64)
        self.snapshot = None
        self.jpeg = b''
        self.lock = threading.Lock()
        self.owner = None
        self.last_seen = 0.
        self.watchdog = watchdog
        bridge = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args): pass

            def do_GET(self):
                with bridge.lock:
                    if self.path == '/state':
                        data = bridge.snapshot
                    elif self.path == '/frame':
                        data = dict(jpeg=base64.b64encode(bridge.jpeg).decode('ascii'),
                                    state=bridge.snapshot)
                    else:
                        self.reply(404,dict(error='Unknown endpoint')); return
                self.reply(200 if data else 503,data or dict(error='Waiting for simulator'))

            def do_POST(self):
                try:
                    size = int(self.headers.get('Content-Length','0'))
                    if not 0 < size <= 4096 or self.path != '/command':
                        raise ValueError('Invalid request')
                    request = json.loads(self.rfile.read(size))
                    done = threading.Event()
                    result = {}
                    bridge.pending.put_nowait((request,done,result))
                    if not done.wait(3):
                        self.reply(503,dict(error='Simulator is not responding')); return
                    self.reply(400 if 'error' in result else 200,result)
                except (ValueError,queue.Full,TypeError) as exc:
                    self.reply(400,dict(error=str(exc)))

            def reply(self,status,data):
                body = json.dumps(data).encode('utf-8')
                try:
                    self.send_response(status)
                    self.send_header('Content-Type','application/json')
                    self.send_header('Content-Length',str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                except (BrokenPipeError,ConnectionResetError): pass

        self.http = ThreadingHTTPServer(('127.0.0.1',port),Handler)
        self.http.daemon_threads = True
        self.thread = threading.Thread(target=self.http.serve_forever,daemon=True)
        self.thread.start()

    @property
    def port(self): return self.http.server_port

    def tick(self,robot,paused=False):
        while True:
            try: request,done,result = self.pending.get_nowait()
            except queue.Empty: break
            try:
                op = request['op']
                if op == 'acquire':
                    if self.owner: raise ValueError('Robot is already controlled by another script')
                    self.owner = uuid.uuid4().hex
                    robot.stop()
                    result['token'] = self.owner
                else:
                    if not self.owner or request.get('token') != self.owner:
                        raise ValueError('Acquire control first')
                    if op == 'drive':
                        speed,angle = int(request['speed']),int(request['angle'])
                        robot.set_speed(speed)
                        robot.set_angle(angle)
                    elif op == 'arduino': robot.send_data(request['data'])
                    elif op == 'stop': robot.stop()
                    elif op == 'heartbeat': pass
                    elif op == 'release':
                        robot.stop(); self.owner = None
                    elif op == 'receive':
                        result['message'] = robot.get_msg_from_buffer() if robot.receive_message() else None
                    else: raise ValueError('Unknown operation: '+str(op))
                self.last_seen = time.monotonic()
                result['ok'] = True
            except (ValueError,TypeError,KeyError,OverflowError) as exc:
                result['error'] = str(exc)
            finally: done.set()
        if self.owner and time.monotonic()-self.last_seen > self.watchdog:
            robot.stop()
            self.owner = None
        if paused and self.owner: robot.stop()

    def publish(self,sim,frame,paused=False):
        ok,jpeg = cv2.imencode('.jpg',frame,[cv2.IMWRITE_JPEG_QUALITY,90])
        with self.lock:
            self.snapshot = dict(sim.telemetry(),paused=paused,remote=bool(self.owner),
                                 pulses_per_meter=sim.config.pulses_per_meter,
                                 steering_sign=sim.config.steering_sign)
            if ok: self.jpeg = jpeg.tobytes()

    def close(self):
        self.http.shutdown()
        self.http.server_close()
        self.thread.join(timeout=2)
