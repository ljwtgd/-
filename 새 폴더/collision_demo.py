import pygame, sys
import numpy as np
import math
import GameEngineFeature as GEF

from constants import *

SW = SCREEN_WIDTH
SH = SCREEN_HEIGHT
PPM = 50.0

DT = 0.001
E = 0.8
PLAY_SPEED = 0.5
CAM_SPEED = 400
ZOOM_SPEED = 2.0

C0 = np.array((SW/(2*PPM), SH/(2*PPM)))
DISPLACEMENT = np.array((0., 0.))

pygame.init()
pygame.display.set_caption("Collision Response Demo")
screen = pygame.display.set_mode((SW, SH))
clock = pygame.time.Clock()

font = pygame.font.SysFont("Arial", 18)

Gravity = GEF.AccField((-np.inf, -np.inf), (np.inf, np.inf), (0, -GRAVITY))
Ground = GEF.Immovable((-np.inf, -np.inf), (np.inf, 0))

acclist = [Gravity]
windlist = []

COLORS = [(100, 160, 255), (255, 160, 100), (160, 100, 255), (100, 100, 160)]


def world_to_screen(pos):
    relpos = np.array(pos) - C0 - DISPLACEMENT
    return (int(SW/2 + relpos[0]*PPM), int(SH/2 - relpos[1]*PPM))


def reset():
    Circle = GEF.Object(position = (3, 8), velocity = (1, 0), mass = 1.0,
                        shape = GEF.Circle(0.4, drag_coefficient = 0.0))

    CircleAngle = GEF.Object(position = (6, 8), velocity = (1, 0), mass = 1.0,
                                shape = GEF.Circle(0.4, drag_coefficient = 0.0),
                                angle = math.radians(30), angularvelocity = 0.0)
        
    Box = GEF.Object(position = (9, 8), velocity = (1, 0), mass = 1.0,
                             shape = GEF.Box(0.8, 0.4, 0.4, drag_coefficient = 0.0))

    BoxAngle = GEF.Object(position = (12, 8), velocity = (1, 0), mass = 1.0,
                     shape = GEF.Box(0.8, 0.4, 0.4, drag_coefficient = 0.0),
                     angle = math.radians(30), angularvelocity = 0.0)

    return [Circle, CircleAngle, Box, BoxAngle]


objlist = reset()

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
                objlist = reset()
                t = 0.0
                lag = 0.0
                paused = False

            elif event.key == pygame.K_r:
                DISPLACEMENT = np.array((SW/(2*PPM), SH/(2*PPM))) - C0

    dt = clock.tick(FPS) / 1000.0

    """CAMERA CONTROL"""
    keys = pygame.key.get_pressed()
    camstep = CAM_SPEED * dt / PPM

    if keys[pygame.K_a] or keys[pygame.K_LEFT]:
        DISPLACEMENT[0] -= camstep

    if keys[pygame.K_d] or keys[pygame.K_RIGHT]:
        DISPLACEMENT[0] += camstep

    if keys[pygame.K_UP]:
        DISPLACEMENT[1] += camstep

    if keys[pygame.K_DOWN]:
        DISPLACEMENT[1] -= camstep

    if keys[pygame.K_w]:
        PPM *= ZOOM_SPEED ** dt

    if keys[pygame.K_s]:
        PPM /= ZOOM_SPEED ** dt

    PPM = max(5.0, min(PPM, 500.0))

    """CALCULATION"""
    if not paused:
        lag += dt * PLAY_SPEED

        while lag >= DT:
            for obj in objlist:
                obj.RK4(DT, acclist, windlist, t)
                obj.ground_collision(Ground, E)

                # 충돌 보정 이후의 위치를 궤적에 반영
                obj.trajectory[-1] = obj.pos.copy()

            t += DT
            lag -= DT

    """SCREEN UPDATE"""
    screen.fill((20, 25, 30))

    # 지면
    ground_y = world_to_screen((0, Ground.ritop[1]))[1]

    if ground_y < SH:
        draw_y = max(0, ground_y)
        pygame.draw.rect(screen, (40, 75, 50), (0, draw_y, SW, SH - draw_y))

    # 물체 및 궤적
    for i, obj in enumerate(objlist):
        color = COLORS[i]

        points = [world_to_screen(pos) for pos in obj.trajectory[::10]]

        if len(points) >= 2:
            pygame.draw.lines(screen, color, False, points, 1)

        screenpos = world_to_screen(obj.pos)
        obj.shape.draw(screen, color, screenpos, PPM, obj.angle)

    """UI"""
    text = font.render("Impulsive Collision Response", True, (255, 255, 255))
    screen.blit(text, (15, 10))

    text = font.render(f"Time: {t:.2f} s | Restitution: {E}", True, (255, 255, 255))
    screen.blit(text, (15, 35))

    for i, obj in enumerate(objlist):
        name = ["Circle", "CircleAngle", "Box", "BoxAngle"][i]

        text = font.render(
            f"{name} | vy: {obj.vel[1]:.2f} m/s | Angular velocity: {obj.avel:.2f} rad/s",
            True, COLORS[i])

        screen.blit(text, (15, 65 + i*25))

    text = font.render(
        "AD/Arrows: Move | WS: Zoom | R: Origin | T: Restart | SPACE: Pause | ESC: Exit",
        True, (230, 230, 230))

    screen.blit(text, (15, SH - 25))

    pygame.display.update()

pygame.quit()
sys.exit()