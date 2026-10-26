import argparse
import importlib.util
import math
import time
from pathlib import Path

import cv2
import numpy as np
import pygame as pg

from .core import Simulator, Arduino, VideoCapture, KINDS, sign_image, ROOT


def main():
    parser = argparse.ArgumentParser(description='EYECAR virtual laboratory')
    parser.add_argument('--scene', type=Path, default=ROOT/'scenes/default.json')
    parser.add_argument('--controller', type=Path, help='Python module with update(robot, camera, dt)')
    parser.add_argument('--headless', type=int, metavar='STEPS', help='Run without a window')
    parser.add_argument('--screenshot', type=Path, help='Save GUI frame and exit')
    parser.add_argument('--server', action='store_true', help='Enable standalone script API on localhost')
    parser.add_argument('--port', type=int, default=8765)
    args = parser.parse_args()
    if args.server and args.controller:
        parser.error('Use --server or --controller, not both')
    sim = Simulator()
    if args.scene.exists(): sim.load(args.scene)
    robot, camera = Arduino(simulator=sim), VideoCapture(sim)
    server = None
    if args.server:
        from .remote import RemoteServer
        server = RemoteServer(args.port)
        server.publish(sim,sim.camera())
        print(f'Python API: http://127.0.0.1:{server.port} — waiting for RobotClient',flush=True)
    controller = None
    if args.controller:
        spec = importlib.util.spec_from_file_location('user_controller',args.controller.resolve())
        controller = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(controller)
    if args.headless is not None:
        try:
            count = 0
            while count < args.headless or (server and args.headless == 0):
                started = time.monotonic()
                if server: server.tick(robot)
                if controller: controller.update(robot,camera,1/30)
                sim.step(1/30)
                if server:
                    server.publish(sim,sim.camera())
                    time.sleep(max(0,1/30-(time.monotonic()-started)))
                count += 1
            print(sim.telemetry())
        finally:
            robot.close(); camera.release()
            if server: server.close()
        return
    pg.init()
    screen = pg.display.set_mode((1320,850))
    pg.display.set_caption('EYECAR | Лаборатория виртуального робота')
    font = pg.font.SysFont('segoeui',17)
    title = pg.font.SysFont('segoeui',27,bold=True)
    small = pg.font.SysFont('segoeui',14)
    clock = pg.time.Clock()
    scene = args.scene
    running, paused, manual = True, False, controller is None
    selected, heading = 'robot', 180
    active = None
    message = 'Выберите объект и щёлкните по карте. Правая кнопка — удалить.'
    if server: message = f'API http://127.0.0.1:{server.port} · запустите отдельный Python-скрипт · Tab вернуть ручное управление'
    map_rect = pg.Rect(24,110,800,600)
    names = ['Робот','STOP','Уступи','Главная','20 км/ч','Переход','Въезд запрещён','Светофор']
    tools = ['robot']+list(KINDS)
    buttons = [(pg.Rect(24+i*159,65,151,32),name,tool) for i,(name,tool) in enumerate(zip(names,tools))]

    def text(value, pos, color=(192,205,223), face=None):
        screen.blit((face or font).render(value,True,color),pos)

    def surface(bgr):
        return pg.surfarray.make_surface(cv2.cvtColor(bgr,cv2.COLOR_BGR2RGB).swapaxes(0,1))

    try:
        while running:
            dt = min(clock.tick(30)/1000,.1)
            for event in pg.event.get():
                if event.type == pg.QUIT: running = False
                if event.type == pg.MOUSEBUTTONDOWN:
                    for rect,_,tool in buttons:
                        if rect.collidepoint(event.pos): selected = tool
                    if map_rect.collidepoint(event.pos):
                        x = (event.pos[0]-map_rect.x)/map_rect.w*sim.config.width
                        y = (event.pos[1]-map_rect.y)/map_rect.h*sim.config.height
                        if event.button == 3:
                            if sim.objects:
                                obj = min(sim.objects,key=lambda o: math.hypot(o.x-x,o.y-y))
                                if math.hypot(obj.x-x,obj.y-y)<.35:
                                    sim.objects.remove(obj)
                                    if active is obj: active = None
                        elif event.button == 1:
                            if selected == 'robot': sim.reset(x,y,math.radians(heading))
                            else: active = sim.add_object(selected,x,y,heading=heading)
                if event.type == pg.KEYDOWN:
                    if event.key == pg.K_ESCAPE: running = False
                    elif event.key == pg.K_SPACE:
                        paused = not paused
                    elif event.key == pg.K_TAB:
                        if server and server.owner:
                            server.owner = None
                        manual = not manual if controller else True
                        robot.stop()
                    elif event.key == pg.K_r: sim.reset()
                    elif event.key == pg.K_q: heading = (heading-15)%360
                    elif event.key == pg.K_e: heading = (heading+15)%360
                    elif event.key == pg.K_s and pg.key.get_mods() & pg.KMOD_CTRL:
                        scene.parent.mkdir(parents=True,exist_ok=True)
                        sim.save(scene); message = 'Сцена сохранена: '+scene.name
                    elif event.key == pg.K_l and pg.key.get_mods() & pg.KMOD_CTRL:
                        try:
                            sim.load(scene); active = None; message = 'Сцена загружена: '+scene.name
                        except (ValueError,KeyError,OSError,TypeError) as exc: message = str(exc)[:100]
                    elif event.key == pg.K_t and active and active.kind == 'traffic_light':
                        active.state = {'red':'green','green':'yellow','yellow':'red'}[active.state]
                    elif event.key == pg.K_a and active and active.kind == 'traffic_light':
                        active.automatic = not active.automatic
                    elif event.key == pg.K_f:
                        target = ROOT/'output/captures'
                        target.mkdir(parents=True,exist_ok=True)
                        name = target/f'frame_{sim.time:.3f}.png'
                        cv2.imwrite(str(name),sim.camera()); message = 'Кадр сохранён: '+name.name
            if server: server.tick(robot,paused)
            if not paused:
                if server and server.owner:
                    pass  # The connected script owns PWM and steering.
                elif manual:
                    keys = pg.key.get_pressed()
                    robot.set_speed(1770 if keys[pg.K_UP] else 1230 if keys[pg.K_DOWN] else 1500)
                    robot.set_angle(120 if keys[pg.K_LEFT] else 60 if keys[pg.K_RIGHT] else 90)
                elif controller:
                    try: controller.update(robot,camera,dt)
                    except Exception as exc:
                        robot.stop(); sim.speed = 0; paused = True
                        message = 'Ошибка алгоритма: '+str(exc)[:100]
                        import traceback
                        traceback.print_exc()
                sim.step(dt)
            screen.fill((13,19,29))
            text('EYECAR', (24,17),(86,224,192),title)
            text('ВИРТУАЛЬНАЯ ЛАБОРАТОРИЯ   /   КОМПЬЮТЕРНОЕ ЗРЕНИЕ И ИИ',(166,27),face=small)
            for rect,name,tool in buttons:
                pg.draw.rect(screen,(28,95,88) if selected==tool else (32,43,59),rect,border_radius=5)
                text(name,(rect.x+9,rect.y+5),(239,245,252))
            screen.blit(pg.transform.smoothscale(surface(sim.texture),map_rect.size),map_rect)
            for obj in sim.objects:
                px = int(map_rect.x+obj.x/sim.config.width*map_rect.w)
                py = int(map_rect.y+obj.y/sim.config.height*map_rect.h)
                sprite = sign_image(obj,sim.time)
                surf = pg.image.frombuffer(cv2.cvtColor(sprite,cv2.COLOR_BGRA2RGBA).tobytes(),(sprite.shape[1],sprite.shape[0]),'RGBA')
                surf = pg.transform.smoothscale(surf,(25,34) if obj.kind=='traffic_light' else (30,30))
                screen.blit(surf,(px-surf.get_width()//2,py-surf.get_height()//2))
                rad = math.radians(obj.heading)
                pg.draw.line(screen,(86,224,192),(px,py),(px+24*math.cos(rad),py+24*math.sin(rad)),2)
                if obj is active: pg.draw.circle(screen,(255,211,90),(px,py),23,1)
            # Four wheels, two decks, blue controller and elevated camera mast.
            robot_surf = pg.Surface((64,46),pg.SRCALPHA)
            for wy in (3,32):
                for wx in (10,39): pg.draw.rect(robot_surf,(80,88,100),(wx,wy,16,11),border_radius=3)
            pg.draw.rect(robot_surf,(185,194,208),(9,12,45,22),border_radius=4)
            pg.draw.rect(robot_surf,(25,100,135),(23,16,22,14),border_radius=2)
            pg.draw.rect(robot_surf,(25,29,36),(42,12,8,22))
            pg.draw.circle(robot_surf,(86,224,192) if sim.led else (75,85,95),(50,23),4)
            rotated = pg.transform.rotate(robot_surf,-math.degrees(sim.heading))
            px,py = map_rect.x+sim.x/sim.config.width*800,map_rect.y+sim.y/sim.config.height*600
            screen.blit(rotated,rotated.get_rect(center=(px,py)))
            pg.draw.rect(screen,(46,60,78),map_rect,1)
            text('КАМЕРА РОБОТА · BGR / OpenCV',(848,111),(86,224,192))
            frame = sim.camera()
            if server: server.publish(sim,frame,paused)
            screen.blit(pg.transform.smoothscale(surface(frame),(448,336)),(848,143))
            text('ТЕЛЕМЕТРИЯ',(848,496),(86,224,192))
            mode = 'ВНЕШНИЙ СКРИПТ' if server and server.owner else 'РУЧНОЙ' if manual else 'PYTHON АЛГОРИТМ'
            lines = [f'Режим: {mode}  {"ПАУЗА" if paused else ""}',
                     f'X {sim.x:.2f} м    Y {sim.y:.2f} м    Курс {math.degrees(sim.heading):.0f}°',
                     f'Скорость {sim.speed:+.2f} м/с   PWM {sim.pwm}',
                     f'Руль {sim.angle}°   Энкодер {sim.telemetry()["encoder"]}',
                     f'Осталось {math.ceil(sim.remaining)} имп.   Время {sim.time:.1f} с',
                     f'Полигон 8 × 6 м   Объектов {len(sim.objects)}',
                     f'Направление нового объекта: {heading}°',
                     'СТОЛКНОВЕНИЕ' if sim.collision else 'Состояние: движение разрешено']
            for i,line in enumerate(lines): text(line,(848,528+i*23))
            text('↑ ↓ газ / тормоз    ← → руль    Пробел пауза    R сброс    Tab режим',(24,727))
            text('Q / E направление    T цвет светофора    A автоцикл    F сохранить кадр',(24,754))
            text('Ctrl+S сохранить сцену    Ctrl+L загрузить    Esc выход',(24,781))
            text(message,(24,818),(255,211,125),small)
            pg.display.flip()
            if args.screenshot:
                pg.image.save(screen,str(args.screenshot)); running = False
    finally:
        robot.close(); camera.release(); pg.quit()
        if server: server.close()


if __name__ == '__main__':
    main()
