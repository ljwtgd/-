import numpy as np
from constants import *
import math
import pygame

"""
관성모멘트, 회전 등을 고려하기 너무 복잡해서 일단 mass 구현된 velocity부터...

class ObjectWAng:
    def __init__(self,
                position = None,
                velocity = None,
                acceleration = None,
                angularvelocity = 0,
                angularacceleration = 0,
                mass = 1.0,
                moment_of_inertia = 1.0):
        self.pos = np.array(position) if position is not None else np.array([0, 0])
        self.vel = np.array(velocity) if velocity is not None else np.array([0, 0])
        self.acc = np.array(acceleration) if acceleration is not None else np.array([0, 0])
        self.avel = angularvelocity
        self.aacc = angularacceleration
        self.m = mass
        self.moi = moment_of_inertia

        self.lastpos = self.pos.copy()

    def apply_force(self, force):
        self.acc += force / self.m

    def apply_torque(self, torque):
        self.aacc += torque / self.moi

    def update(self, dt):
        temp = self.pos.copy()
        self.vel += self.acc * dt
        self.pos += self.pos - self.lastpos + self.acc * (dt ** 2)
        self.avel += self.aacc * dt
        self.lastpos = temp
"""

class Shape:
    def __init__(self):
        pass

    def get_area(self):
        pass

    def draw(self, screen, color, pos, ppm, angle = 0.0):
        pass

    def get_projected_area(self, relvel, angle = 0.0):
        pass

    def get_moi(self, mass):
        pass

    def get_vertices(self, angle = 0.0):
        pass

    def get_ground_candidates(self, angle = 0.0):
        pass

class Circle(Shape):
    def __init__(self, radius, drag_coefficient = 0.47):
        super().__init__()
        self.r  = radius
        self.dc = drag_coefficient

    def get_area(self):
        return math.pi * self.r * self.r

    def draw(self, screen, color, pos, ppm, angle = 0.0):
        pygame.draw.circle(screen, color, pos, self.r * ppm)

        endpoint = (pos[0] + self.r * math.cos(angle) * ppm, pos[1] + self.r * math.sin(angle) * ppm)
        pygame.draw.line(screen, (255, 255, 255), pos, endpoint, 1)

    def get_projected_area(self, relvel, angle = 0.0):
        return self.get_area()

    def get_bottom_offset(self, angle = 0.0):
        bt_offset = self.r
        return bt_offset

    def get_moi(self, mass):
        return 2/5 * mass * self.r * self.r

    def get_vertices(self, angle = 0.0):
        pass

    def get_ground_candidates(self, angle=0):
        return np.array([[0.0, -self.r]])

class Box(Shape):
    def __init__(self, width, height, depth, drag_coefficient = 1.05):
        super().__init__()
        self.w = width
        self.h = height
        self.d = depth
        self.dc = drag_coefficient

    def get_area(self):
        return self.w * self.h

    def rotate(self, angle = 0.0):
        rotation = np.array(((math.cos(angle), -math.sin(angle)), (math.sin(angle), math.cos(angle))))
        return rotation

    def get_vertices(self, angle = 0.0):
        # 회전 후의 점. 좌상단 > 좌하단 > 우하단 > 우상단
        vertices = np.array([[-self.w/2, self.h/2], [-self.w/2, -self.h/2], [self.w/2, -self.h/2], [self.w/2, self.h/2]]).T
        rotation = self.rotate(angle)
        rotated_vertices = rotation.dot(vertices).T
        return rotated_vertices

    def draw(self, screen, color, pos, ppm, angle = 0.0):
        vertices = self.get_vertices(angle) * ppm
        pygame.draw.polygon(screen, color, np.array((vertices[:, 0] + pos[0], -vertices[:, 1] + pos[1])).T)

    def get_projected_area(self, relvel, angle = 0.0): # 공기의 관점에서 물체의 상대속도 - 항력 공식과 방향이 같음 / vobj - vair
        rotation = self.rotate(-angle)
        local_relvel = rotation.dot(relvel)

        den = np.linalg.norm(local_relvel)
        if den == 0:
            return 0
        return self.d * (self.h * abs(local_relvel[0]) + self.w * abs(local_relvel[1])) / den

    def get_bottom_offset(self, angle = 0.0):
        rotated_vertices = self.get_vertices(angle)
        bt_offset = -min(rotated_vertices[:, 1])
        return bt_offset

    def get_moi(self, mass):
        return mass * (self.w ** 2 + self.h ** 2) / 12

    def get_ground_candidates(self, angle=0):
        return self.get_vertices(angle)

class WindField:
    def __init__(self, lefbot = None, ritop = None, Velocity = None):
        self.vel = np.array(Velocity, dtype = float) if Velocity is not None else np.array((0., 0.))
        self.lefbot = np.array(lefbot, dtype = float) if lefbot is not None else np.array([0., 0.])
        self.ritop = np.array(ritop, dtype = float) if ritop is not None else np.array([0., 0.])

class UniformWind(WindField):
    def __init__(self, velocity):
        self.vel = np.array(velocity, dtype=float)

    def get_velocity(self, pos, t = 0.0):
        return self.vel.copy()

class ShearWind(WindField):
    def __init__(self, ref_velocity, ref_height, ground_height, alpha):
        self.refv = np.array(ref_velocity, dtype = float)
        self.refh = ref_height
        self.gh = ground_height
        self.alpha = alpha

    def get_velocity(self, pos, t = 0.0):
        height = max(0.0, pos[1] - self.gh)
        return self.refv * (height / self.refh) ** self.alpha

class GustWind(WindField):
    def __init__(self):
        pass

    def get_velocity(self, pos, t=0.0):
        pass  # 추후 구현

class AccField:
    """영역과 가속도 표현"""
    def __init__(self, lefbot = None, ritop = None, Acc = None):
        self.acc = np.array(Acc, dtype = float) if Acc is not None else np.array((0., 0.))
        self.lefbot = np.array(lefbot, dtype = float) if lefbot is not None else np.array([0., 0.])
        self.ritop = np.array(ritop, dtype = float) if ritop is not None else np.array([0., 0.])

class Object:
    def __init__(self, position = None, velocity = None, mass = 1.0, shape = None, angle = 0.0, angularvelocity = 0.0):
        self.pos = np.array(position, dtype = float) if position is not None else np.array([0., 0.])
        self.vel = np.array(velocity, dtype = float) if velocity is not None else np.array([0., 0.])
        self.m = mass
        self.shape = shape if shape is not None else Circle(radius = 1)
        self.trajectory = [self.pos.copy()]
        self.angle = angle
        self.avel = angularvelocity
        self.moi = self.shape.get_moi(self.m)

    def sum_of_acc(self, acclist, windlist, pos = None, vel = None, angle = None, t = 0.0):
        """현재 위치 기준 알짜가속도 구하기"""
        if pos is None:
            pos = self.pos
        if vel is None:
            vel = self.vel
        if angle is None:
            angle = self.angle

        accsum = np.array((0., 0.), dtype = float)
        for i in acclist:
            if pos[0] < i.lefbot[0] or pos[0] > i.ritop[0] or pos[1] < i.lefbot[1] or pos[1] > i.ritop[1]:
                continue
            accsum += i.acc

        windsum = np.array((0., 0.), dtype = float)
        for i in windlist:
            windsum += i.get_velocity(pos, t)

        relvel = vel - windsum
        area = self.shape.get_projected_area(relvel, angle)
        dragforce = -1 / 2 * AIR_DENSITY * self.shape.dc * area * np.linalg.norm(relvel) * relvel
        return accsum + dragforce / self.m

    def sum_of_aacc(self, torque = 0.0, pos = None, vel = None, angle = None, avel = None, t = 0.0):
        return torque / self.moi

    def ExplEul(self, dt, acclist, windlist, t, torque = 0.0):
        # explicit euler method : 가속도 > 위치 > 속도
        acc = np.array(self.sum_of_acc(acclist, windlist, t = t), dtype = float)
        self.pos += self.vel * dt
        self.vel += acc * dt

        self.trajectory.append(self.pos.copy())

        aacc = self.sum_of_aacc(torque)
        self.angle += self.avel * dt
        self.avel += aacc * dt

    def SemiImplEul(self, dt, acclist, windlist, t, torque = 0.0):
        # semi-implicit euler method : 가속도 > 속도 > 위치
        acc = np.array(self.sum_of_acc(acclist, windlist, t = t), dtype = float)
        self.vel += acc * dt
        self.pos += self.vel * dt

        self.trajectory.append(self.pos.copy())

        aacc = self.sum_of_aacc(torque)
        self.avel += aacc * dt
        self.angle += self.avel * dt

    def Heun(self, dt, acclist, windlist, t, torque = 0.0):
        # heun's method, improved euler : 
        acc = np.array(self.sum_of_acc(acclist, windlist, t = t), dtype = float)
        evalpos = self.pos + self.vel * dt
        evalvel = self.vel + acc * dt
        evalangle = self.angle + self.avel * dt
        evalacc = np.array(self.sum_of_acc(acclist, windlist, evalpos, evalvel, angle = evalangle, t = t + dt), dtype = float)

        aacc = self.sum_of_aacc(torque, self.pos, self.vel, self.angle, self.avel, t)
        evalavel = self.avel + aacc * dt
        evalaacc = self.sum_of_aacc(torque = torque, pos = evalpos, vel = evalvel, angle = evalangle, avel = evalavel, t = t + dt)

        self.pos += (dt / 2) * (self.vel + evalvel)
        self.vel += (dt / 2) * (acc + evalacc)
        self.angle += (dt / 2) * (self.avel + evalavel)
        self.avel += (dt / 2) * (aacc + evalaacc)
        self.trajectory.append(self.pos.copy())

    def RK4(self, dt, acclist, windlist, t, torque = 0.0):
        # RK4
        k_1ve = self.vel.copy()
        k_1ac = np.array(self.sum_of_acc(acclist, windlist, self.pos, self.vel, self.angle, t = t), dtype = float)
        k_1av = self.avel
        k_1aa = self.sum_of_aacc(torque = torque, pos = self.pos, vel = k_1ve, angle = self.angle, avel = self.avel, t = t)

        k_2ve = self.vel + (dt / 2) * k_1ac
        k_2ac = np.array(self.sum_of_acc(acclist, windlist, self.pos + (dt/2) * k_1ve, k_2ve, self.angle + (dt/2) * k_1av, t = t + dt/2))
        k_2av = self.avel + (dt/2) * k_1aa
        k_2aa = self.sum_of_aacc(torque = torque, pos = self.pos + (dt/2) * k_1ve, vel = k_2ve, angle = self.angle + (dt/2) * k_1av, avel = k_2av, t = t + dt/2)

        k_3ve = self.vel + (dt / 2) * k_2ac
        k_3ac = np.array(self.sum_of_acc(acclist, windlist, self.pos + (dt / 2) * k_2ve, k_3ve, self.angle + (dt/2) * k_2av, t = t + dt/2))
        k_3av = self.avel + (dt/2) * k_2aa
        k_3aa = self.sum_of_aacc(torque = torque, pos = self.pos + (dt/2) * k_2ve, vel = k_3ve, angle = self.angle + (dt/2) * k_2av, avel = k_3av, t = t + dt/2)

        k_4ve = self.vel + dt * k_3ac
        k_4ac = np.array(self.sum_of_acc(acclist, windlist, self.pos + dt * k_3ve, k_4ve, self.angle + dt * k_3av, t = t + dt))
        k_4av = self.avel + dt * k_3aa
        k_4aa = self.sum_of_aacc(torque = torque, pos = self.pos + dt * k_3ve, vel = k_4ve, angle = self.angle + dt * k_3av, avel = k_4av, t = t + dt)

        self.pos += (dt / 6) * (k_1ve + 2*k_2ve + 2*k_3ve + k_4ve)
        self.vel += (dt / 6) * (k_1ac + 2*k_2ac + 2*k_3ac + k_4ac)
        self.angle += (dt/6) * (k_1av + 2*k_2av + 2*k_3av + k_4av)
        self.avel += (dt/6) * (k_1aa + 2*k_2aa + 2*k_3aa + k_4aa)
        self.trajectory.append(self.pos.copy())

    def ground_collision(self, ground, e):
        contacts = self.get_ground_contacts(ground)
        if not contacts:
            return
        
        for r, normal, depth in contacts:
            self.apply_collision_impulse(r, normal, e)
        max_depth = max(contact[2] for contact in contacts)
        self.pos[1] += max_depth

    def get_ground_contacts(self, ground):
        # 수치적분 직후 호출
        normal = np.array((0, 1), dtype = float)
        candidates = self.shape.get_ground_candidates(self.angle) # 회전 후 꼭짓점
        world_candidates = candidates + self.pos # local 위치를 global에 더함 > 월드좌표 계산
        depth = ground.ritop[1] - world_candidates[:, 1] # 월드좌표가 ground 밑에 있다면
        cond = depth >= 0
        contactpoints = np.where(cond)[0] # 접촉점으로 취급
        contacts = []
        for i in contactpoints:
            contacts.append((candidates[i], normal, depth[i]))
        return contacts

    def apply_collision_impulse(self, r, normal, e):
        point_vel = self.vel + self.avel * np.array((-r[1], r[0]))
        normal_vel = point_vel.dot(normal)
        if normal_vel >= 0:
            return
        if abs(normal_vel) < 0.5:
            e = 0.0
        rn = r[0] * normal[1] - r[1] * normal[0]
        j = -(1+e) * normal_vel / (1/self.m + rn**2/self.moi)
        J = j * normal

        self.vel += J / self.m
        self.avel += (r[0]*J[1] - r[1]*J[0]) / self.moi

class Immovable:
    def __init__(self, lefbot = None, ritop = None):
        self.lefbot = np.array(lefbot, dtype = float) if lefbot is not None else np.array([0., 0.])
        self.ritop = np.array(ritop, dtype = float) if ritop is not None else np.array([0., 0.])