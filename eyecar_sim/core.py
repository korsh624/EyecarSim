import json
import math
from collections import deque
from dataclasses import dataclass, asdict
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
KINDS = ('stop', 'yield', 'priority', 'speed_20', 'pedestrian', 'no_entry', 'traffic_light')


@dataclass
class Config:
    width: float = 8.0
    height: float = 6.0
    wheelbase: float = 0.26
    length: float = 0.38
    body_width: float = 0.24
    max_speed: float = 2.0
    acceleration: float = 2.0
    pulses_per_meter: float = 100.0
    steering_sign: float = -1.0
    camera_height: float = 0.32
    camera_pitch: float = 18.0
    camera_fov: float = 75.0
    camera_width: int = 640
    camera_rows: int = 480
    noise: float = 0.0


@dataclass
class RoadObject:
    kind: str
    x: float
    y: float
    heading: float = 180.0
    state: str = 'red'
    automatic: bool = False
    phase: float = 0.0

    def light(self, time):
        if not self.automatic:
            return self.state
        t = (time + self.phase) % 18
        return 'red' if t < 8 else 'green' if t < 16 else 'yellow'


class Simulator:
    """Deterministic world. x points right, y down; heading clockwise in radians."""
    def __init__(self, config=None, seed=0):
        self.config = config or Config()
        self.rng = np.random.default_rng(seed)
        self.objects = []
        self.responses = deque()
        self.time = 0.0
        self.closed = False
        self.texture = self._load_track()
        self.reset()

    def _load_track(self):
        cache = ROOT / 'assets' / 'polygon.png'
        if not cache.exists():
            import pymupdf
            source = ROOT / 'output/pdf/polygon_8x6m.pdf'
            if not source.exists():
                raise FileNotFoundError('Track PDF missing: ' + str(source))
            with pymupdf.open(source) as doc:
                page = doc[0]
                pix = page.get_pixmap(matrix=pymupdf.Matrix(2048 / page.rect.width, 1536 / page.rect.height), alpha=False)
                cache.parent.mkdir(exist_ok=True)
                pix.save(str(cache))
        texture = cv2.imread(str(cache))
        if texture is None:
            raise ValueError('Cannot read track texture')
        return texture

    def reset(self, x=4.0, y=0.50, heading=0.0):
        self.x, self.y, self.heading = float(x), float(y), float(heading)
        self.speed = 0.0
        self.pwm, self.angle, self.led = 1500, 90, False
        self.distance = self.remaining = 0.0
        self.dist_mode = False
        self.collision = False
        self.responses.clear()

    def add_object(self, kind, x, y, **kwargs):
        if kind not in KINDS:
            raise ValueError('Unknown road object: ' + kind)
        if not (0 <= x <= self.config.width and 0 <= y <= self.config.height):
            raise ValueError('Object outside track')
        obj = RoadObject(kind, float(x), float(y), **kwargs)
        if obj.state not in ('red', 'yellow', 'green'):
            raise ValueError('Invalid traffic light state')
        self.objects.append(obj)
        return obj

    def step(self, dt=1/30):
        if not math.isfinite(dt) or not 0 < dt <= 1:
            raise ValueError('dt must be in (0, 1]')
        # Small substeps keep dynamics and encoder stopping independent of frame rate.
        n = math.ceil(dt / 0.005)
        for _ in range(n):
            self._integrate(dt / n)
        return self.telemetry()

    def _integrate(self, dt):
        c = self.config
        self.time += dt
        target = (self.pwm - 1500) / 900 * c.max_speed
        self.speed += float(np.clip(target - self.speed, -c.acceleration * dt, c.acceleration * dt))
        travel = self.speed * dt
        if self.dist_mode:
            limit = self.remaining / c.pulses_per_meter
            travel = math.copysign(min(abs(travel), limit), travel)
        turn = math.radians((self.angle - 90) * c.steering_sign)
        new_heading = self.heading + travel / c.wheelbase * math.tan(turn)
        nx = self.x + travel * math.cos((self.heading + new_heading)/2)
        ny = self.y + travel * math.sin((self.heading + new_heading)/2)
        # Chassis bounding circle against the physical perimeter and sign poles.
        radius = math.hypot(c.length, c.body_width) / 2
        hit = not (radius <= nx <= c.width-radius and radius <= ny <= c.height-radius)
        hit |= any(math.hypot(nx-o.x, ny-o.y) < radius+0.025 for o in self.objects)
        self.collision = bool(hit)
        if hit:
            self.pwm, self.speed = 1500, 0.
        else:
            self.x, self.y, self.heading = nx, ny, new_heading % (2*math.pi)
            self.distance += abs(travel)
            if self.dist_mode:
                self.remaining = max(0., self.remaining - abs(travel) * c.pulses_per_meter)
                if self.remaining < 1e-8:
                    self.pwm, self.speed, self.dist_mode = 1500, 0., False

    def telemetry(self):
        return dict(time=self.time, x=self.x, y=self.y, heading=self.heading,
                    speed=self.speed, pwm=self.pwm, angle=self.angle, led=self.led,
                    encoder=int(self.distance*self.config.pulses_per_meter),
                    remaining=math.ceil(self.remaining), collision=self.collision)

    def save(self, path):
        data = dict(version=1, config=asdict(self.config),
                    spawn=dict(x=self.x, y=self.y, heading=self.heading),
                    objects=[asdict(o) for o in self.objects])
        Path(path).write_text(json.dumps(data, indent=2), encoding='utf-8')

    def load(self, path):
        data = json.loads(Path(path).read_text(encoding='utf-8'))
        if data['version'] != 1:
            raise ValueError('Unsupported scene version')
        config = Config(**data['config'])
        if min(config.width, config.height, config.wheelbase, config.pulses_per_meter,
               config.camera_height, config.camera_width, config.camera_rows) <= 0:
            raise ValueError('Scene dimensions must be positive')
        self.config = config
        self.objects = []
        for obj in data['objects']:
            self.add_object(**obj)
        self.reset(**data['spawn'])
        self.time = 0.

    def camera(self):
        c = self.config
        w, h = c.camera_width, c.camera_rows
        f = w / (2 * math.tan(math.radians(c.camera_fov)/2))
        u, v = np.meshgrid((np.arange(w)-w/2)/f, (np.arange(h)-h/2)/f)
        pitch = math.radians(c.camera_pitch)
        down = math.sin(pitch) + v*math.cos(pitch)
        forward = math.cos(pitch) - v*math.sin(pitch)
        scale = c.camera_height / np.maximum(down, 1e-6)
        a = self.heading
        wx = self.x + scale*(forward*math.cos(a)-u*math.sin(a))
        wy = self.y + scale*(forward*math.sin(a)+u*math.cos(a))
        tx = (wx/c.width*(self.texture.shape[1]-1)).astype(np.float32)
        ty = (wy/c.height*(self.texture.shape[0]-1)).astype(np.float32)
        frame = cv2.remap(self.texture, tx, ty, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=(85,90,85))
        frame[down <= 0] = (170,155,135)
        # World-oriented vertical sign planes, projected with the same camera model.
        for obj in sorted(self.objects, key=lambda o: -math.hypot(o.x-self.x, o.y-self.y)):
            dx, dy = self.x-obj.x, self.y-obj.y
            if dx*math.cos(math.radians(obj.heading))+dy*math.sin(math.radians(obj.heading)) <= 0:
                continue
            sprite = sign_image(obj, self.time)
            ow, oh = (0.18, 0.40) if obj.kind == 'traffic_light' else (0.25, 0.25)
            z = 0.42
            side = math.radians(obj.heading-90)
            points = []
            valid = True
            for horizontal, height in [(-ow/2,z+oh/2),(ow/2,z+oh/2),(ow/2,z-oh/2),(-ow/2,z-oh/2)]:
                dx = obj.x+horizontal*math.cos(side)-self.x
                dy = obj.y+horizontal*math.sin(side)-self.y
                depth = dx*math.cos(a)+dy*math.sin(a)
                right = -dx*math.sin(a)+dy*math.cos(a)
                dz = c.camera_height-height
                zz = depth*math.cos(pitch)+dz*math.sin(pitch)
                yy = dz*math.cos(pitch)-depth*math.sin(pitch)
                if zz <= .05:
                    valid = False
                    break
                points.append((w/2+f*right/zz,h/2+f*yy/zz))
            if valid:
                src = np.float32([[0,0],[sprite.shape[1]-1,0],[sprite.shape[1]-1,sprite.shape[0]-1],[0,sprite.shape[0]-1]])
                matrix = cv2.getPerspectiveTransform(src, np.float32(points))
                overlay = cv2.warpPerspective(sprite, matrix, (w,h))
                mask = overlay[:,:,3:4].astype(float)/255
                frame = (frame*(1-mask)+overlay[:,:,:3]*mask).astype(np.uint8)
        if c.noise > 0:
            frame = np.clip(frame.astype(float)+self.rng.normal(0,c.noise,frame.shape),0,255).astype(np.uint8)
        return frame


def sign_image(obj, time=0):
    """RGBA-like BGRA sprites, shared by map and camera."""
    im = np.zeros((160,120,4) if obj.kind == 'traffic_light' else (128,128,4), np.uint8)
    white, red, blue = (255,255,255,255), (25,25,230,255), (210,95,15,255)
    if obj.kind == 'traffic_light':
        cv2.rectangle(im,(30,3),(90,155),(25,25,25,255),-1)
        for i,(name,col) in enumerate([('red',red),('yellow',(0,220,255,255)),('green',(30,220,30,255))]):
            cv2.circle(im,(60,30+i*50),19,col if obj.light(time)==name else (55,55,55,255),-1)
    elif obj.kind == 'stop':
        pts = np.array([(64+58*math.cos(math.pi/8+i*math.pi/4),64+58*math.sin(math.pi/8+i*math.pi/4)) for i in range(8)], np.int32)
        cv2.fillPoly(im,[pts],white); cv2.fillPoly(im,[((pts-64)*.89+64).astype(np.int32)],red)
        cv2.putText(im,'STOP',(17,74),cv2.FONT_HERSHEY_SIMPLEX,.8,white,2,cv2.LINE_AA)
    elif obj.kind in ('speed_20','no_entry'):
        cv2.circle(im,(64,64),60,red,-1)
        if obj.kind == 'no_entry':
            cv2.rectangle(im,(20,52),(108,76),white,-1)
        else:
            cv2.circle(im,(64,64),47,white,-1)
            cv2.putText(im,'20',(24,83),cv2.FONT_HERSHEY_SIMPLEX,1.6,(0,0,0,255),4,cv2.LINE_AA)
    elif obj.kind == 'yield':
        cv2.fillPoly(im,[np.array([[4,9],[124,9],[64,122]])],red)
        cv2.fillPoly(im,[np.array([[23,21],[105,21],[64,99]])],white)
    elif obj.kind == 'priority':
        cv2.fillPoly(im,[np.array([[64,3],[125,64],[64,125],[3,64]])],white)
        cv2.fillPoly(im,[np.array([[64,15],[113,64],[64,113],[15,64]])],(0,215,255,255))
    else:
        cv2.rectangle(im,(4,4),(124,124),blue,-1)
        cv2.fillPoly(im,[np.array([[64,17],[114,108],[14,108]])],white)
        cv2.circle(im,(64,47),8,(0,0,0,255),-1)
        for p,q in [((64,55),(58,78)),((58,78),(44,96)),((58,78),(79,96)),((61,63),(81,72))]:
            cv2.line(im,p,q,(0,0,0,255),6)
    return im


class Arduino:
    def __init__(self, port='SIM', baudrate=115200, timeout=0, charset='utf-8', attempts=5, simulator=None):
        self.sim = simulator or Simulator()
        self.charset, self.rxBuffer, self.closed = charset, '', False

    def check_connection(self, timeout=3):
        return not self.closed

    def send_data(self, data):
        if self.closed:
            raise RuntimeError('Arduino is closed')
        data = data.removeprefix('*').removesuffix('|')
        name, _, value = data.partition(':')
        s = self.sim
        if name == 'PING': s.responses.append('PONG')
        elif name == 'STOP':
            s.pwm = 1500
            s.responses.append('OK_STOP')
        elif name == 'SET_SPEED': s.pwm = int(np.clip(int(value),600,2400))
        elif name == 'SET_ANGLE': s.angle = int(np.clip(int(value),55,125))
        elif name == 'SET_LED': s.led = int(value) >= 1
        elif name == 'SET_DIST':
            s.remaining = max(0,int(value))
            s.dist_mode = s.remaining > 0
            s.responses.append('OK_DIST:' + str(int(s.remaining)))
        elif name == 'GET_DIST': s.responses.append('STAT_DIST:' + str(math.ceil(s.remaining)))
        else: raise ValueError('Unknown command: ' + data)

    def set_speed(self, speed): self.send_data(f'SET_SPEED:{speed}')
    def set_angle(self, angle): self.send_data(f'SET_ANGLE:{angle}')
    def set_led(self, state): self.send_data(f'SET_LED:{state}')
    def set_dist(self, dist): self.send_data(f'SET_DIST:{dist}')
    def get_dist(self): self.send_data('GET_DIST')
    def stop(self): self.send_data('STOP')

    def receive_message(self):
        if self.sim.responses:
            self.rxBuffer = self.sim.responses.popleft()
            return True
        return False

    def get_msg_from_buffer(self):
        msg, self.rxBuffer = self.rxBuffer, ''
        return msg

    def close(self):
        if not self.closed:
            self.stop()
            self.closed = True


class VideoCapture:
    """OpenCV-style camera. Time advances explicitly via Simulator.step()."""
    def __init__(self, simulator):
        self.sim, self.opened = simulator, True
    def isOpened(self): return self.opened
    def read(self): return (True,self.sim.camera()) if self.opened else (False,None)
    def release(self): self.opened = False
    close = release
    def set(self, prop, value):
        if prop in (cv2.CAP_PROP_FRAME_WIDTH,cv2.CAP_PROP_FRAME_HEIGHT) and 16 <= int(value) <= 4096:
            setattr(self.sim.config,'camera_width' if prop == cv2.CAP_PROP_FRAME_WIDTH else 'camera_rows',int(value))
            return True
        return False
    def get(self, prop):
        return {cv2.CAP_PROP_FRAME_WIDTH:self.sim.config.camera_width,
                cv2.CAP_PROP_FRAME_HEIGHT:self.sim.config.camera_rows}.get(prop,0)
