"""Blocking SDK for standalone scripts connected to a running simulator."""
import base64
import json
import math
import time
from urllib.request import Request, urlopen
from urllib.error import HTTPError

import cv2
import numpy as np


class RobotClient:
    def __init__(self,url='http://127.0.0.1:8765',timeout=4):
        self.url = url.rstrip('/')
        self.timeout = timeout
        self.token = None
        self.rxBuffer = ''
        self.angle = 90
        self.speed = 1500
        self.token = self._post('acquire')['token']

    def _request(self,path,data=None):
        payload = None if data is None else json.dumps(data).encode('utf-8')
        request = Request(self.url+path,data=payload,headers={'Content-Type':'application/json'})
        try:
            with urlopen(request,timeout=self.timeout) as response:
                return json.load(response)
        except HTTPError as exc:
            detail = json.loads(exc.read()).get('error',str(exc))
            raise RuntimeError(detail) from exc

    def _post(self,op,**kwargs):
        return self._request('/command',dict(op=op,token=self.token,**kwargs))

    def heartbeat(self): self._post('heartbeat')

    def telemetry(self):
        self.heartbeat()
        return self._request('/state')

    def read(self):
        self.heartbeat()
        data = self._request('/frame')
        frame = cv2.imdecode(np.frombuffer(base64.b64decode(data['jpeg']),np.uint8),cv2.IMREAD_COLOR)
        return frame is not None,frame

    def frames(self,fps=30):
        if fps <= 0: raise ValueError('fps must be positive')
        while self.token:
            start = time.monotonic()
            ok,frame = self.read()
            if not ok: raise RuntimeError('Camera is unavailable')
            yield frame
            time.sleep(max(0,1/fps-(time.monotonic()-start)))

    def drive(self,speed=1570,angle=90):
        self._post('drive',speed=int(speed),angle=int(angle))
        self.speed,self.angle = int(speed),int(angle)

    def send_data(self,data): self._post('arduino',data=data)
    def set_speed(self,speed):
        self.send_data(f'SET_SPEED:{int(speed)}'); self.speed = int(speed)
    def set_angle(self,angle):
        self.send_data(f'SET_ANGLE:{int(angle)}'); self.angle = int(angle)
    def set_led(self,state): self.send_data(f'SET_LED:{int(state)}')
    def set_dist(self,pulses): self.send_data(f'SET_DIST:{int(pulses)}')
    def get_dist(self): self.send_data('GET_DIST')
    def receive_message(self):
        message = self._post('receive')['message']
        self.rxBuffer = message or ''
        return message is not None
    def get_msg_from_buffer(self):
        message,self.rxBuffer = self.rxBuffer,''
        return message
    def stop(self):
        self._post('stop'); self.speed = 1500

    def _check(self,state,deadline):
        if time.monotonic()>deadline: raise TimeoutError('Action timed out (check pause and road layout)')
        if state['collision']: raise RuntimeError('Robot collided with an obstacle or boundary')

    def follow_line(self,seconds=None,distance=None,speed=1570,timeout=60):
        """Follow camera markings until elapsed simulation seconds OR distance in metres."""
        if (seconds is None)==(distance is None):
            raise ValueError('Specify exactly one of seconds or distance')
        if (seconds if seconds is not None else distance) <= 0 or not 1500 < speed <= 2400:
            raise ValueError('Positive duration/distance and forward PWM required')
        initial = self.telemetry()
        previous_error = 0.
        deadline = time.monotonic()+timeout
        try:
            while True:
                state = self.telemetry()
                self._check(state,deadline)
                progress = state['time']-initial['time'] if seconds is not None else (state['encoder']-initial['encoder'])/initial['pulses_per_meter']
                if progress >= (seconds if seconds is not None else distance): break
                if state['paused']:
                    time.sleep(.03); continue
                ok,frame = self.read()
                if not ok: raise RuntimeError('Camera is unavailable')
                error = lane_error(frame)
                if error is None: raise RuntimeError('Lane markings lost; robot stopped')
                correction = 35*error+12*(error-previous_error)
                sign = -1 if initial['steering_sign'] < 0 else 1
                angle = int(np.clip(90-sign*correction,55,125))
                previous_error = error
                self.drive(speed,angle)
                time.sleep(.025)
        finally: self.stop()

    def turn_left(self,degrees=90,speed=1650,timeout=30):
        """Forward left arc; uses simulator heading feedback, not visual intersection detection."""
        if not 0 < degrees <= 360 or not 1500 < speed <= 2400:
            raise ValueError('degrees in (0, 360] and forward PWM required')
        initial = self.telemetry()
        previous = initial['heading']
        total = 0.
        deadline = time.monotonic()+timeout
        steering_sign = -1 if initial['steering_sign'] < 0 else 1
        try:
            while total < math.radians(degrees)-.015:
                state = self.telemetry()
                self._check(state,deadline)
                delta = (previous-state['heading']+math.pi)%(2*math.pi)-math.pi
                total += delta
                previous = state['heading']
                remaining = degrees-math.degrees(total)
                steering = min(35,max(4,remaining*1.5))
                angle = round(90-steering_sign*steering)
                if not state['paused']:
                    self.drive(min(speed,1570) if remaining < 20 else speed,angle)
                time.sleep(.01)
        finally:
            self.stop()
            self.set_angle(90)

    def run(self,steps):
        """Execute [{'action':'follow_line','distance':1}, ...] sequentially."""
        actions = {'follow_line':self.follow_line,'turn_left':self.turn_left,'stop':self.stop}
        try:
            for step in steps:
                params = dict(step)
                name = params.pop('action')
                if name not in actions: raise ValueError('Unknown action: '+str(name))
                actions[name](**params)
        finally: self.stop()

    def close(self):
        if self.token:
            try: self._post('release')
            finally: self.token = None
    def __enter__(self): return self
    def __exit__(self,*args): self.close()


def lane_error(frame):
    """Nearest white boundaries around image centre; normalized signed steering error."""
    h,w = frame.shape[:2]
    mask = cv2.inRange(frame,(215,215,215),(255,255,255))
    errors = []
    for row in (int(h*.65),int(h*.75),int(h*.85)):
        xs = np.flatnonzero(mask[max(0,row-2):row+3].max(axis=0))
        left,right = xs[xs<w//2],xs[xs>=w//2]
        if len(left) and len(right):
            errors.append((w/2-(left[-1]+right[0])/2)/(w/2))
    return float(np.median(errors)) if errors else None
