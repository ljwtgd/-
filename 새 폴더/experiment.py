import numpy as np
import matplotlib.pyplot as plt
import GameEngineFeature as GEF

from constants import *

DT = 0.005
MAX_TIME = 30.0
GROUND_HEIGHT = 0.0

#INIT_POS = (0.0, 2.0) # 위로 던지기 - 초기 위치와 속도
#INIT_VEL = (14.0, 12.0)

INIT_POS = (0.0, 15.0) # 낙하 - 초기 위치와 속도
INIT_VEL = (0.0, 0.0)

INIT_ANGLE = 0.0
INIT_AVEL = 3.0

MASS = 0.3
WIDTH = 0.8
HEIGHT = 0.2
DEPTH = 0.3
CD = 1.05

WIND_VEL = (5.0, 0.0) # 우측으로 부는 바람
REF_HEIGHT = 5.0
ALPHA = 1/7

Gravity = GEF.AccField((-np.inf, -np.inf), (np.inf, np.inf), (0.0, -abs(GRAVITY)))
Uniform = GEF.UniformWind(WIND_VEL)
Shear = GEF.ShearWind(WIND_VEL, REF_HEIGHT, GROUND_HEIGHT, ALPHA)

acclist = [Gravity]

# 실험 이름, 항력계수, 바람장, 초기 각속도
cases = [
    ("A. Gravity", 0.0, [], 0.0),
    ("B. Gravity + Drag", CD, [], 0.0),
    ("C. Uniform Wind", CD, [Uniform], 0.0),
    ("D. Uniform Wind + Rotation", CD, [Uniform], INIT_AVEL),
    ("E. Shear Wind + Rotation", CD, [Shear], INIT_AVEL),
    ("F. Gravity + Rotation", 0.0, [], INIT_AVEL)
]


def ground_gap(obj):
    return obj.pos[1] - obj.shape.get_bottom_offset(obj.angle) - GROUND_HEIGHT


def simulate(case):
    name, dc, windlist, avel = case

    shape = GEF.Box(WIDTH, HEIGHT, DEPTH, drag_coefficient=dc)
    obj = GEF.Object(position=INIT_POS, velocity=INIT_VEL, mass=MASS,
                     shape=shape, angle=INIT_ANGLE, angularvelocity=avel)

    t = 0.0
    poslist = [obj.pos.copy()]
    landed = False

    # 최초 지면 접촉까지 수치적분
    while t < MAX_TIME:
        prevpos = obj.pos.copy()
        prevgap = ground_gap(obj)

        obj.RK4(DT, acclist, windlist, t)

        curgap = ground_gap(obj)

        # 최초 접촉 위치와 시간 선형보간
        if prevgap > 0 and curgap <= 0:
            ratio = prevgap / (prevgap - curgap)
            pos = prevpos + ratio * (obj.pos - prevpos)

            poslist.append(pos.copy())
            t += ratio * DT
            landed = True
            break

        t += DT
        poslist.append(obj.pos.copy())

    if not landed:
        raise RuntimeError(name + ": Ground not reached")

    poslist = np.array(poslist)

    distance = poslist[-1, 0] - poslist[0, 0]
    maxheight = np.max(poslist[:, 1])
    duration = t

    return name, poslist, distance, maxheight, duration


if __name__ == "__main__":
    results = []

    for case in cases:
        results.append(simulate(case))

    # 실험 결과 출력
    print("=" * 90)
    print(f"{'Case':<32}{'Range (m)':>16}{'Max Height (m)':>20}{'Duration (s)':>18}")
    print("=" * 90)

    for name, poslist, distance, maxheight, duration in results:
        print(f"{name:<32}{distance:>16.4f}{maxheight:>20.4f}{duration:>18.4f}")

    # 궤적 그래프
    plt.figure(figsize=(10, 6))

    for name, poslist, distance, maxheight, duration in results:
        plt.plot(poslist[:, 0], poslist[:, 1], label=name, linewidth=2)

    plt.axhline(GROUND_HEIGHT, color="black", linewidth=1)

    plt.title("Projectile Trajectory Comparison")
    plt.xlabel("Horizontal Position (m)")
    plt.ylabel("Center of Mass Height (m)")

    plt.axis("equal")
    plt.grid(True, alpha=0.3)
    plt.legend()
    plt.tight_layout()

    plt.savefig("experiment_trajectory.png", dpi=300, bbox_inches="tight")
    plt.show()