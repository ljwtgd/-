import pygame, sys
import numpy as np
import GameEngineFeature as GEF

from constants import *
from experiment import (cases, acclist, DT, MAX_TIME, GROUND_HEIGHT,
                           INIT_POS, INIT_VEL, INIT_ANGLE, MASS,
                           WIDTH, HEIGHT, DEPTH, ground_gap)

SW = SCREEN_WIDTH
SH = SCREEN_HEIGHT

INIT_PPM = min((SW - 80) / 42, (SH - 180) / 14)
PPM = INIT_PPM

C0 = np.array(((SW/2 - 40)/INIT_PPM,
               GROUND_HEIGHT + (SH/2 - 60)/INIT_PPM))

DISPLACEMENT = np.array((0., 0.))

CAM_SPEED = 400
ZOOM_SPEED = 2.0
PLAY_SPEED = 0.5

COLORS = [
    (230, 230, 230),
    (255, 100, 100),
    (100, 160, 255),
    (100, 230, 150),
    (210, 150, 255),
    (255, 210, 80)
]

"""초기화"""
pygame.init()
pygame.display.set_caption("Projectile Trajectory Comparison")

screen = pygame.display.set_mode((SW, SH))
clock = pygame.time.Clock()

font = pygame.font.SysFont("Arial", 18)
smallfont = pygame.font.SysFont("Arial", 15)


def world_to_screen(pos):
    relpos = np.array(pos) - C0 - DISPLACEMENT
    return (int(SW/2 + relpos[0]*PPM),
            int(SH/2 - relpos[1]*PPM))


def screen_to_world(pos):
    relpos = np.array(((pos[0] - SW/2)/PPM,
                      -(pos[1] - SH/2)/PPM))
    return relpos + C0 + DISPLACEMENT


def reset():
    objlist = []
    trajlist = []
    landedlist = []
    timelist = []

    for name, dc, windlist, avel in cases:
        shape = GEF.Box(WIDTH, HEIGHT, DEPTH, drag_coefficient = dc)

        obj = GEF.Object(position = INIT_POS, velocity = INIT_VEL,
                         mass = MASS, shape = shape,
                         angle = INIT_ANGLE, angularvelocity = avel)

        objlist.append(obj)
        trajlist.append([obj.pos.copy()])
        landedlist.append(False)
        timelist.append(0.0)

    return objlist, trajlist, landedlist, timelist


objlist, trajlist, landedlist, timelist = reset()

TestFinished = False
paused = False

lag = 0.0
t = 0.0


while not TestFinished:

    """EVENT"""
    for event in pygame.event.get():

        if event.type == pygame.QUIT:
            TestFinished = True

        elif event.type == pygame.KEYDOWN:

            if event.key == pygame.K_ESCAPE:
                TestFinished = True

            elif event.key == pygame.K_SPACE:
                paused = not paused

            elif event.key == pygame.K_t:
                objlist, trajlist, landedlist, timelist = reset()
                t = 0.0
                lag = 0.0
                paused = False

            elif event.key == pygame.K_r:
                # 월드 원점을 화면 좌하단으로 이동
                DISPLACEMENT = np.array((SW/(2*PPM), SH/(2*PPM))) - C0


    dt = clock.tick(FPS) / 1000.0

    """CAMERA CONTROL"""
    keys = pygame.key.get_pressed()

    camstep = CAM_SPEED * dt / PPM

    if keys[pygame.K_UP]:
        DISPLACEMENT[1] += camstep

    if keys[pygame.K_DOWN]:
        DISPLACEMENT[1] -= camstep

    if keys[pygame.K_a] or keys[pygame.K_LEFT]:
        DISPLACEMENT[0] -= camstep

    if keys[pygame.K_d] or keys[pygame.K_RIGHT]:
        DISPLACEMENT[0] += camstep

    if keys[pygame.K_w]:
        PPM *= ZOOM_SPEED ** dt

    if keys[pygame.K_s]:
        PPM /= ZOOM_SPEED ** dt

    PPM = max(5.0, min(PPM, 500.0))


    """CALCULATION"""
    if not paused and not all(landedlist) and t < MAX_TIME:

        lag += dt * PLAY_SPEED

        while lag >= DT and not all(landedlist) and t < MAX_TIME:

            for i, obj in enumerate(objlist):

                if landedlist[i]:
                    continue

                name, dc, windlist, avel = cases[i]

                prevpos = obj.pos.copy()
                prevangle = obj.angle
                prevgap = ground_gap(obj)

                #RK4로 적분
                obj.RK4(DT, acclist, windlist, t)

                curgap = ground_gap(obj)

                # 최초 지면 접촉 위치 및 시간 선형보간
                if prevgap > 0 and curgap <= 0:
                    ratio = prevgap / (prevgap - curgap)

                    obj.pos = prevpos + ratio*(obj.pos - prevpos)
                    obj.angle = prevangle + ratio*(obj.angle - prevangle)

                    timelist[i] = t + ratio*DT
                    landedlist[i] = True

                trajlist[i].append(obj.pos.copy())

            t += DT
            lag -= DT


    """SCREEN UPDATE"""
    screen.fill((20, 25, 30))

    # 지면 렌더링
    ground_y = world_to_screen((0, GROUND_HEIGHT))[1]

    if ground_y < SH:
        draw_y = max(0, ground_y)
        pygame.draw.rect(screen, (40, 75, 50),
                         (0, draw_y, SW, SH - draw_y))


    # 화면에 포함되는 월드 좌표의 범위
    left = screen_to_world((0, 0))[0]
    right = screen_to_world((SW, 0))[0]

    interval = 5

    if PPM > 100:
        interval = 1

    elif PPM < 15:
        interval = 10

    start = int(np.floor(left/interval))*interval
    end = int(np.ceil(right/interval))*interval

    # 지면 거리 눈금
    for x in range(start, end + interval, interval):
        sx, sy = world_to_screen((x, GROUND_HEIGHT))

        if 0 <= sy <= SH:
            pygame.draw.line(screen, (150, 150, 150),
                             (sx, sy - 4), (sx, sy + 4), 1)

            text = smallfont.render(str(x) + " m", True, (200, 200, 200))
            screen.blit(text, (sx - 10, sy + 8))


    # 물체 및 이동 궤적
    for i, obj in enumerate(objlist):
        color = COLORS[i]

        if len(trajlist[i]) >= 2:
            points = [world_to_screen(pos) for pos in trajlist[i]]
            pygame.draw.lines(screen, color, False, points, 2)

        screenpos = world_to_screen(obj.pos)

        obj.shape.draw(screen, color, screenpos, PPM, obj.angle)

        text = smallfont.render(chr(65 + i), True, color)
        screen.blit(text, (screenpos[0] + 6, screenpos[1] - 20))


    """UI"""
    # UI는 카메라 위치 및 배율과 독립적으로 표시
    pygame.draw.rect(screen, (20, 25, 30), (0, 0, SW, 175))

    title = font.render("Projectile Trajectory Comparison",
                        True, (255, 255, 255))
    screen.blit(title, (15, 10))


    # 실험별 조건 및 결과
    for i, case in enumerate(cases):
        name = case[0]
        obj = objlist[i]

        distance = obj.pos[0] - INIT_POS[0]

        if landedlist[i]:
            status = f"Range: {distance:.2f} m / Time: {timelist[i]:.2f} s"

        else:
            status = f"x: {distance:.2f} m"

        text = smallfont.render(name + " | " + status, True, COLORS[i])
        screen.blit(text, (15, 40 + i*20))


    # 시뮬레이션 시간
    text = font.render(f"Time: {t:.2f} s", True, (255, 255, 255))
    screen.blit(text, (SW - 180, 10))

    # 확대 배율
    text = smallfont.render(f"Zoom: {PPM/INIT_PPM:.2f}x",
                            True, (255, 255, 255))
    screen.blit(text, (SW - 180, 35))

    # 카메라 위치
    campos = C0 + DISPLACEMENT

    text = smallfont.render(f"Camera: ({campos[0]:.1f}, {campos[1]:.1f})",
                            True, (255, 255, 255))
    screen.blit(text, (SW - 180, 55))

    # 실험 상태
    if all(landedlist):
        text = font.render("Experiment Finished", True, (255, 255, 255))
        screen.blit(text, (SW - 180, 80))

    elif paused:
        text = font.render("Paused", True, (255, 255, 255))
        screen.blit(text, (SW - 180, 80))


    # 조작 안내
    pygame.draw.rect(screen, (20, 25, 30), (0, SH - 30, SW, 30))

    text = smallfont.render(
        "AD/Arrows: Move | WS: Zoom | R: Origin | T: Restart | SPACE: Pause | ESC: Exit",
        True, (230, 230, 230))

    screen.blit(text, (15, SH - 22))

    pygame.display.update()


pygame.quit()
sys.exit()