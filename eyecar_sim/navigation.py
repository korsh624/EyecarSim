"""Map-based navigation on the supplied road artwork (metres, clockwise yaw)."""
import heapq
import math
import time

import cv2
import numpy as np


class NavigationError(ValueError):
    pass


class RoadMap:
    def __init__(self, sim, resolution=.025):
        self.width, self.height = sim.config.width, sim.config.height
        self.resolution = resolution
        white = cv2.inRange(sim.texture,(200,200,200),(255,255,255))
        white = cv2.dilate(white,np.ones((3,3),np.uint8))
        count,labels,stats,_ = cv2.connectedComponentsWithStats(255-white)
        # Solid white outlines separate the road from logo islands and the outside.
        border = set(np.concatenate((labels[0],labels[-1],labels[:,0],labels[:,-1])))
        candidates = [i for i in range(1,count) if i not in border]
        if not candidates: raise NavigationError('Не удалось выделить дорогу из карты')
        road_id = max(candidates,key=lambda i:stats[i,cv2.CC_STAT_AREA])
        mask = (labels==road_id).astype(np.uint8)*255
        # Close thin dashed markings and transverse stop bars, retain solid road edges.
        pixels = max(3,round(.065/sim.config.width*mask.shape[1])|1)
        mask = cv2.morphologyEx(mask,cv2.MORPH_CLOSE,
                                cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(pixels,pixels)))
        size = (round(self.width/resolution)+1,round(self.height/resolution)+1)
        self.road = cv2.resize(mask,size,interpolation=cv2.INTER_NEAREST)>0
        self.clearance = cv2.distanceTransform(self.road.astype(np.uint8),cv2.DIST_L2,5)*resolution
        self.gradient_y,self.gradient_x = np.gradient(self.clearance,resolution)

    def cell(self,x,y):
        return round(x/self.resolution),round(y/self.resolution)

    def distance(self,x,y):
        ix,iy = self.cell(x,y)
        if not (0<=ix<self.road.shape[1] and 0<=iy<self.road.shape[0]): return 0.
        return float(self.clearance[iy,ix])

    def body_fits(self,x,y,heading,sim,margin=0.):
        c = sim.config
        # Check the perimeter and centre of the rectangular chassis.
        co,si = math.cos(heading),math.sin(heading)
        for forward in (-c.length/2,0,c.length/2):
            for side in (-c.body_width/2-margin,0,c.body_width/2+margin):
                px,py = x+forward*co-side*si,y+forward*si+side*co
                if self.distance(px,py)<.012: return False
        # Core physics uses a circumscribed circle for physical poles and perimeter.
        radius = math.hypot(c.length,c.body_width)/2
        if not (radius<=x<=c.width-radius and radius<=y<=c.height-radius): return False
        return not any(math.hypot(x-o.x,y-o.y)<radius+.04 for o in sim.objects)

    def goal(self,x,y,sim):
        if not (0<=x<=self.width and 0<=y<=self.height) or self.distance(x,y)<.04:
            raise NavigationError('Цель вне дороги. Щёлкните внутри дорожной полосы.')
        # A click near a line snaps locally to a safe chassis-centre position.
        options = []
        for dx in np.arange(-.18,.181,.03):
            for dy in np.arange(-.18,.181,.03):
                px,py = x+dx,y+dy
                if self.distance(px,py) >= sim.config.body_width/2+.025:
                    options.append((dx*dx+dy*dy,px,py))
        if not options: raise NavigationError('У цели нет места для робота')
        _,x,y = min(options)
        return float(x),float(y)

    def plan(self,sim,goal,max_nodes=150000):
        gx,gy = self.goal(*goal,sim)
        start = (sim.x,sim.y,sim.heading)
        if not self.body_fits(*start,sim):
            raise NavigationError('Робот вне полосы или слишком близко к краю/стойке. Переставьте его вдоль дороги.')
        step = .12
        # Motion primitives respect the steering limit and do not turn on the spot.
        max_curve = math.tan(math.radians(35))/sim.config.wheelbase
        curves = (0.,max_curve,-max_curve,max_curve/2,-max_curve/2)
        def key(p): return (round(p[0]/.06),round(p[1]/.06),round(p[2]%(2*math.pi)/(math.pi/18))%36)
        def heuristic(p): return math.hypot(p[0]-gx,p[1]-gy)
        sk = key(start)
        costs, poses, parents = {sk:0.}, {sk:start}, {sk:None}
        todo = [(heuristic(start),0,sk)]
        serial = 0
        expanded = 0
        deadline = time.monotonic()+6
        end = None
        while todo and expanded<max_nodes:
            if expanded%256==0 and time.monotonic()>deadline:
                raise NavigationError('Не удалось найти маршрут за 6 с. Попробуйте другую точку или направление старта.')
            _,_,current = heapq.heappop(todo)
            p = poses[current]
            if heuristic(p)<.10:
                end = current; break
            expanded += 1
            for curve in curves:
                valid = True
                for fraction in (.5,1.):
                    travel = step*fraction
                    a = p[2]+travel*curve
                    if curve:
                        x = p[0]+(math.sin(a)-math.sin(p[2]))/curve
                        y = p[1]+(math.cos(p[2])-math.cos(a))/curve
                    else:
                        x,y = p[0]+travel*math.cos(a),p[1]+travel*math.sin(a)
                    if not self.body_fits(x,y,a,sim,margin=.035): valid=False; break
                if not valid: continue
                nxt = (x,y,a%(2*math.pi))
                nk = key(nxt)
                clearance = self.distance(x,y)
                ix,iy = self.cell(x,y)
                # Prefer the right half of the corridor over riding its dashed centre.
                inward_right = -math.sin(a)*self.gradient_x[iy,ix]+math.cos(a)*self.gradient_y[iy,ix]
                lane_cost = .6*abs(clearance-.19)/.19+.5*max(0,float(inward_right))
                cost = costs[current]+step*(1+.04/max(.03,clearance)+lane_cost+.025*abs(curve))
                if cost>=costs.get(nk,float('inf')): continue
                costs[nk],poses[nk],parents[nk] = cost,nxt,current
                serial += 1
                heapq.heappush(todo,(cost+heuristic(nxt)*1.15,serial,nk))
        if end is None:
            raise NavigationError('Маршрут не найден: проверьте направление робота, свободный проезд и цель.')
        path = []
        while end is not None:
            path.append(poses[end]); end=parents[end]
        path.reverse()
        return np.array(path), (gx,gy)


class Navigator:
    def __init__(self,sim):
        self.map = RoadMap(sim)
        self.path = None
        self.goal = None
        self.active = False
        self.status = 'Выберите цель на дороге'
        self.index = 0

    def cancel(self,robot,status='Маршрут отменён'):
        self.active = False
        self.status = status
        robot.stop()
        robot.set_angle(90)

    def start(self,sim,robot,x,y):
        self.cancel(robot,'Построение маршрута…')
        self.path = None
        self.path,self.goal = self.map.plan(sim,(x,y))
        self.index,self.active = 0,True
        self.status = f'Маршрут: {self.length:.1f} м'
        robot.set_dist(0)

    @property
    def length(self):
        return 0. if self.path is None else float(np.linalg.norm(np.diff(self.path[:,:2],axis=0),axis=1).sum())

    def update(self,sim,robot,dt):
        if not self.active: return
        if sim.collision:
            self.cancel(robot,'Столкновение. Выберите новую цель.'); return
        if not self.map.body_fits(sim.x,sim.y,sim.heading,sim):
            self.cancel(robot,'Граница дороги или препятствие. Движение остановлено.'); return
        position = np.array([sim.x,sim.y])
        stop_distance = float(np.linalg.norm(position-self.path[-1,:2]))
        if stop_distance<.08:
            self.cancel(robot,'Цель достигнута'); return
        # Track the trajectory with pure pursuit; pose comes from simulated localization.
        last = min(len(self.path),self.index+15)
        nearest = self.index+int(np.argmin(np.linalg.norm(self.path[self.index:last,:2]-position,axis=1)))
        self.index = nearest
        target = nearest
        while target<len(self.path)-1 and np.linalg.norm(self.path[target,:2]-position)<.19:
            target += 1
        dx,dy = self.path[target,:2]-position
        local_y = -dx*math.sin(sim.heading)+dy*math.cos(sim.heading)
        curvature = 2*local_y/max(.01,dx*dx+dy*dy)
        steering = math.degrees(math.atan(sim.config.wheelbase*curvature))/sim.config.steering_sign
        angle = int(np.clip(90+steering,55,125))
        speed = min(.34,.17+.15/(1+abs(curvature)))
        speed = min(speed,max(.07,math.sqrt(2*sim.config.acceleration*max(0,stop_distance-.045))))
        # Check the next short motion before giving throttle.
        travel = max(.05,abs(sim.speed)*.20)
        a = sim.heading+travel*math.tan(math.radians((angle-90)*sim.config.steering_sign))/sim.config.wheelbase
        nx = sim.x+travel*math.cos((sim.heading+a)/2)
        ny = sim.y+travel*math.sin((sim.heading+a)/2)
        if not self.map.body_fits(nx,ny,a,sim):
            self.cancel(robot,'Проезд заблокирован или недостаточно места для поворота.'); return
        robot.set_angle(angle)
        robot.set_speed(round(1500+speed/sim.config.max_speed*900))
