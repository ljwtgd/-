import GameEngineFeature as GEF
import numpy as np
import pygame, sys

from constants import *
PPM = PIXELS_PER_METER
SH = SCREEN_HEIGHT
SW = SCREEN_WIDTH
C0 = np.array([SW / (2 * PPM), SH / (2 * PPM)], dtype = float)
DISPLACEMENT = np.array((0, 0), dtype = float)

"""이런저런 초기화"""
pygame.init()

font = pygame.font.SysFont(None, 24)

pygame.display.set_caption('Trajectory')
screen  = pygame.display.set_mode((SW, SH))
TestFinished = False
clock = pygame.time.Clock()

def world_to_screen(pos):
    return np.array(((pos[0] - (C0[0] + DISPLACEMENT[0])) * PPM + SW / 2,
                     SH - (pos[1] - (C0[1] + DISPLACEMENT[1])) * PPM - SH / 2))

"""객체 선언 (Object, Force 등)"""
"""
    객체 움직임 : 미터 단위로 관리. 미터 당 픽셀을 정해놓고 왜 안썼지 하는 의문에서 출발하였음.
    기존 계산 : 픽셀 위치, 속도, 가속도의 계산을 0, 0 기준으로 하고, 그대로 렌더링함.
    미터 당 픽셀을 쓰고자 했던 처음 의도 : 픽셀 단위로 직접 계산하지 않고 대충 몇미터,
    몇미터퍼세컨드, 몇미터퍼제곱세컨드로 인수를 넣으면 알아서 계산해주길 바랬음
    구현한 코드(position에 픽셀 수를 넣고 있었음)를 보니 처음 의도와 맞는 것 같지 않아
    왼쪽 아래를 0, 0으로 계산하도록 하지 않고, 렌더링 과정에서 변환해주며 ppm을 곱해
    미터 단위의 인수를 넣을 수 있도록 하였음.
"""

ExplicitEuler = GEF.Object(
    position = (1, 3),
    velocity = (8, 10),
    mass = 0.1,
    shape = shapeforcalc[1])
SemiImplicitEuler = GEF.Object(
    position = (1, 3),
    velocity = (8, 10),
    mass = 20,
    shape = shapeforcalc[1])
HeunMethod = GEF.Object(
    position = (1, 3),
    velocity = (8, 10),
    mass = 0.1,
    shape = shapeforcalc[1])
RungeKutta4 = GEF.Object(
    position = (1, 3),
    velocity = (8, 10),
    mass = 20,
    shape = shapeforcalc[1])

Ground = GEF.Immovable((-np.inf, -np.inf), (np.inf, SH * 0.2 / PPM))

Gravity = GEF.AccField((-np.inf, -np.inf), (np.inf, np.inf), (0, -GRAVITY))
Wind_Uniform = GEF.UniformWind(velocity = (5, 0))
Wind_Shear = GEF.ShearWind(ref_velocity = (15, 0), ref_height = 10, ground_height = Ground.ritop[1], alpha = 0.5)
Acc_List = [Gravity]
Wind_List = [Wind_Shear]

#dtlist = list() #디버깅용
lag = 0
fixed_dt = 1 / FPS
sim_time = 0.0

while not TestFinished:
    # 종료 조건
    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            TestFinished = True

        elif event.type == pygame.KEYDOWN:
            if event.key == pygame.K_r:
                PPM = PIXELS_PER_METER
                C0 = np.array([SW / (2 * PPM), SH / (2 * PPM)], dtype = float)
                DISPLACEMENT = np.array((0, 0), dtype = float)
            elif event.key == pygame.K_o:
                C0 = np.array([SW / (2 * PPM), SH / (2 * PPM)], dtype = float)
                DISPLACEMENT = np.array((0, 0), dtype = float)

    keys = pygame.key.get_pressed()

    if keys[pygame.K_w]:
        if PPM < PIXELS_PER_METER * 3:
            PPM *= 1.03
    if keys[pygame.K_s]:
        if PPM > PIXELS_PER_METER * 0.1:
            PPM *= 0.97
    if keys[pygame.K_a]:
        DISPLACEMENT[0] -= 30 / PPM
    if keys[pygame.K_d]:
        DISPLACEMENT[0] += 30 / PPM
    if keys[pygame.K_UP]:
        DISPLACEMENT[1] += 30 / PPM
    if keys[pygame.K_DOWN]:
        DISPLACEMENT[1] -= 30 / PPM
    if keys[pygame.K_LEFT]:
        DISPLACEMENT[0] -= 30 / PPM
    if keys[pygame.K_RIGHT]:
        DISPLACEMENT[0] += 30 / PPM

    """CALCULATION"""
    dt = clock.tick(FPS) / 1000.0

    lag += dt
    while lag >= fixed_dt:
        #dtlist.append(fixed_dt) #디버깅용
        ExplicitEuler.ExplEul(fixed_dt, Acc_List, Wind_List, sim_time)
        SemiImplicitEuler.SemiImplEul(fixed_dt, Acc_List, Wind_List, sim_time)
        HeunMethod.Heun(fixed_dt, Acc_List, Wind_List, sim_time)
        RungeKutta4.RK4(fixed_dt, Acc_List, Wind_List, sim_time)
        sim_time += fixed_dt
        lag -= fixed_dt

    """SCREEN UPDATE, 그릴 때 (position:단위_미터 - DISPLACEMENT) * PPM 할것. x좌표는 상관없는데 y좌표는 앞 term을 SH에서 빼줘야됨"""
    screen.fill((0,0,0))

    ground_y = SH / 2 - (Ground.ritop[1] - C0[1] - DISPLACEMENT[1]) * PPM
    if ground_y < SH:
        top = max(0, ground_y)
        pygame.draw.rect(screen, (0, 100, 0), pygame.Rect(0, top, SW, SH - top)
    )
    for t in ExplicitEuler.trajectory:
        if t[1] >= Ground.ritop[1]:
            pygame.draw.circle(screen, (127, 127, 127), world_to_screen(t), 2)
    for t in SemiImplicitEuler.trajectory:
        if t[1] >= Ground.ritop[1]:
            pygame.draw.circle(screen, (255, 0, 0), world_to_screen(t), 2)
    for t in HeunMethod.trajectory:
        if t[1] >= Ground.ritop[1]:
            pygame.draw.circle(screen, (0, 255, 0), world_to_screen(t), 2)
    for t in RungeKutta4.trajectory:
        if t[1] >= Ground.ritop[1]:
            pygame.draw.circle(screen, (0, 0, 255), world_to_screen(t), 2)

    if ExplicitEuler.pos[1] >= Ground.ritop[1]:
        ExplicitEuler.shape.draw(screen, (127, 127, 127), world_to_screen(ExplicitEuler.pos), PPM)
    if SemiImplicitEuler.pos[1] >= Ground.ritop[1]:
        SemiImplicitEuler.shape.draw(screen, (25, 0, 0), world_to_screen(SemiImplicitEuler.pos), PPM)
    if HeunMethod.pos[1] >= Ground.ritop[1]:
        HeunMethod.shape.draw(screen, (0, 255, 0), world_to_screen(HeunMethod.pos), PPM)
    if RungeKutta4.pos[1] >= Ground.ritop[1]:
        RungeKutta4.shape.draw(screen, (0, 0, 255), world_to_screen(RungeKutta4.pos), PPM)

    zoom_text = font.render(
        f"Zoom: {PPM / PIXELS_PER_METER:.3f}x",
        True, (255, 255, 255))
    screen.blit(zoom_text, (10, 10))
    pygame.display.update()
pygame.quit()
sys.exit()