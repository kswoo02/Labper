# -*- coding: utf-8 -*-
# ============================================================
# pour_sim: 자갈 붓기 물리 시뮬레이터 (MuJoCo)
#
# 실제 로봇 붓기(pour_unit / pour_move)를 흉내 냄:
#   - 붓는 병: pour_move.py 의 병 모양 (길이 193mm, 입구 지름 50mm, 목 25mm, 몸통 지름 63mm)
#   - 로봇 팔은 그리지 않고, 그리퍼가 잡은 점(병 바닥에서 GRIP_H 위)을 축으로 병을 직접 돌림
#     (실제도 TCP 고정, 툴 Z축으로만 돌림)
#   - 자갈: 같은 크기 공 (지름 GRAVEL_D). 크기·마찰은 실제 pour.db 결과에 맞춰 고름
#   - 로봇 힘 측정은 "병 안에 남은 자갈 무게 + 측정 흔들림(정규분포)" 으로 흉내 냄
#     (실제 관절 마찰·자세 오차는 흉내 내지 않음. 흔들림 크기는 실제 tilt_probe 시험에서 본 값)
#
# 이 파일은 시뮬레이터 본체. 실험은 experiments.py 에서 부름.
# ============================================================
import math
import numpy as np
import mujoco

# --- 병 모양 (m) ---
L_TOTAL = 0.193        # 병 길이
R_BODY = 0.0315        # 몸통 바깥 반지름 (지름 63mm)
R_MOUTH = 0.025        # 입구 바깥 반지름 (지름 50mm)
NECK_L = 0.025         # 목 길이
SHOULDER_L = 0.015     # 몸통 -> 목 으로 좁아지는 구간 길이 (치수 없음, 추정)
WALL = 0.002           # 실제 벽 두께 (추정). 안쪽 반지름 계산에만 씀
WALL_SIM = 0.006       # 시뮬레이션 벽 두께: 안쪽 면은 같고 바깥으로 두껍게 (얇으면 자갈이 뚫고 나감)
GRIP_H = 0.067         # 잡는 점 높이: 병 바닥에서 (A_X Z 104.7 과 병 입구 Z 230.95 차이 126mm -> 193-126)
N_SEG = 24             # 둥근 벽을 이만큼의 판으로 나눔

# --- 자갈 (기본값, 보정으로 바꿈) ---
GRAVEL_D = 0.008       # 공 지름 (m)
STONE_RHO = 2650.0     # 돌 밀도 (kg/m3)
BOTTLE_EMPTY_G = 80.0  # 빈 병 무게 (g, 사용자 확인)

TIMESTEP = 0.002


def _ring(name, z0, z1, r0, r1, wall, nseg, rgba):
    """z0 -> z1 동안 반지름 r0 -> r1 로 변하는 벽 (판 nseg 개). 병 좌표계 (z = 병 축, 0 = 바닥)"""
    out = []
    zc, dz, dr = (z0 + z1) / 2, z1 - z0, r1 - r0
    slant = math.hypot(dz, dr)
    tilt = math.atan2(dr, dz)              # 판이 축에서 기운 각도 (좁아지면 -)
    rc = (r0 + r1) / 2
    half_w = math.pi * rc / nseg * 1.15     # 판끼리 살짝 겹치게
    for i in range(nseg):
        a = 2 * math.pi * i / nseg
        # 판 중심 (벽 두께 절반만큼 바깥으로)
        x, y = (rc + wall / 2) * math.cos(a), (rc + wall / 2) * math.sin(a)
        # 회전: 먼저 축 기준 a 만큼, 그 다음 판을 tilt 만큼 (판 자기 y축 기준)
        q = _quat_mul(_quat_axis([0, 0, 1], a), _quat_axis([0, 1, 0], tilt))
        out.append(f'<geom name="{name}{i}" type="box" size="{wall/2:.5f} {half_w:.5f} {slant/2 + wall/2:.5f}" '
                   f'pos="{x:.5f} {y:.5f} {zc:.5f}" quat="{q[0]:.6f} {q[1]:.6f} {q[2]:.6f} {q[3]:.6f}" rgba="{rgba}" class="wall"/>')
    return out


def _quat_axis(axis, ang):
    s = math.sin(ang / 2)
    return [math.cos(ang / 2), axis[0] * s, axis[1] * s, axis[2] * s]


def _quat_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return [w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2]


def bottle_geoms(rgba="0.75 0.85 0.95 0.35"):
    """붓는 병 벽 geom 들. 좌표: 병 바닥 가운데가 (0,0,-GRIP_H) 가 되게 (몸체 원점 = 잡는 점)"""
    body_l = L_TOTAL - NECK_L - SHOULDER_L
    rb, rm = R_BODY - WALL, R_MOUTH - WALL          # 안쪽 반지름
    g = []
    off = -GRIP_H
    g.append(f'<geom name="bottom" type="cylinder" size="{R_BODY + WALL_SIM:.5f} {WALL_SIM/2:.5f}" pos="0 0 {off - WALL_SIM/2:.5f}" rgba="{rgba}" class="wall"/>')
    g += _ring("body", off, off + body_l, rb, rb, WALL_SIM, N_SEG, rgba)
    g += _ring("shoulder", off + body_l, off + body_l + SHOULDER_L, rb, rm, WALL_SIM, N_SEG, rgba)
    g += _ring("neck", off + body_l + SHOULDER_L, off + L_TOTAL, rm, rm, WALL_SIM, N_SEG, rgba)
    return g


def build_xml(n_gravel, gravel_d=GRAVEL_D, friction=0.6, roll=0.0, receiver=True, seed=0):
    """붓는 병(mocap) + 자갈 n 개 + 받는 통(바닥 상자, 무게만 셈) 모델"""
    r = gravel_d / 2
    m = STONE_RHO * 4 / 3 * math.pi * r ** 3
    walls = "\n      ".join(bottle_geoms())
    # 자갈은 병 안에 격자로 쌓아 두고 떨어뜨려 자리 잡게 함
    rb = R_BODY - WALL - r * 1.05
    rng = np.random.default_rng(seed)
    pts = []
    step = gravel_d * 1.15
    z = -GRIP_H + r * 1.1
    body_top = -GRIP_H + L_TOTAL - NECK_L - SHOULDER_L
    r_neck = R_MOUTH - WALL - r * 1.3
    while len(pts) < n_gravel:
        lim = rb if z < body_top else r_neck     # 몸통보다 높은 층은 입구 안쪽 폭으로만 (위에서 떨어져 들어감)
        nx = int(2 * lim / step)
        for ix in range(nx + 1):
            for iy in range(nx + 1):
                x, y = -lim + ix * step, -lim + iy * step
                x += rng.uniform(-0.06, 0.06) * gravel_d
                y += rng.uniform(-0.06, 0.06) * gravel_d
                if x * x + y * y <= lim * lim and len(pts) < n_gravel:
                    pts.append((x, y, z))
        z += step
    gravel = "\n    ".join(
        f'<body name="g{i}" pos="{x:.5f} {y:.5f} {z + 0.3:.5f}"><freejoint/>'
        f'<geom type="sphere" size="{r:.5f}" mass="{m:.6f}" class="gravel"/></body>'
        for i, (x, y, z) in enumerate(pts))
    rec = ""
    if receiver:
        # 받는 통: 붓는 쪽 아래에 넓은 상자 (깔때기 대신. 자갈이 병 밖으로 나오면 부은 것으로 셈)
        rec = '<geom name="floor" type="plane" size="1 1 0.01" pos="0 0 0" rgba="0.3 0.3 0.3 1"/>'
    xml = f"""
<mujoco model="pour">
  <option timestep="{TIMESTEP}" gravity="0 0 -9.81" cone="pyramidal" solver="CG" iterations="30" ls_iterations="10"/>
  <size memory="300M"/>
  <default>
    <default class="wall"><geom friction="{friction} 0.005 0.0001" condim="3" solref="0.008 1" contype="1" conaffinity="1"/></default>
    <default class="gravel"><geom friction="{friction} 0.005 {roll}" condim="{6 if roll > 0 else 3}" solref="0.008 1" contype="1" conaffinity="1" rgba="0.55 0.5 0.45 1"/></default>
  </default>
  <worldbody>
    <light pos="0 -0.5 1" dir="0 0.4 -1"/>
    {rec}
    <body name="bottle" mocap="true" pos="0 0 0.3">
      {walls}
    </body>
    {gravel}
  </worldbody>
</mujoco>"""
    return xml, m


class PourSim:
    """병을 잡은 점 기준으로 기울였다 세우는 시뮬레이션. 각도는 deg (0 = 똑바로 섬)"""

    PIVOT = np.array([0.0, 0.0, 0.3])   # 잡는 점 위치 (월드)

    def __init__(self, gravel_g, gravel_d=GRAVEL_D, friction=0.6, roll=0.0, seed=0):
        r = gravel_d / 2
        m1 = STONE_RHO * 4 / 3 * math.pi * r ** 3 * 1000   # g
        n = int(round(gravel_g / m1))
        self.xml, self.m1 = build_xml(n, gravel_d, friction, roll, seed=seed)
        self.m1 *= 1000.0                      # g
        self.model = mujoco.MjModel.from_xml_string(self.xml)
        self.data = mujoco.MjData(self.model)
        self.n = n
        self.angle = 0.0
        self.t = 0.0
        self.rng = np.random.default_rng(seed)
        self.gid0 = self.model.body("g0").id
        self._set_angle(0.0)
        mujoco.mj_forward(self.model, self.data)
        self.settle(1.5)

    # --- 병 자세 ---
    def _set_angle(self, deg):
        self.angle = deg
        q = _quat_axis([0, 1, 0], math.radians(deg))   # 병 축을 +X 쪽으로 넘어뜨림 (입구가 +X 로)
        self.data.mocap_pos[0] = self.PIVOT
        self.data.mocap_quat[0] = q

    def step(self, n=1):
        for _ in range(n):
            mujoco.mj_step(self.model, self.data)
        self.t += n * TIMESTEP

    def settle(self, sec):
        self.step(int(sec / TIMESTEP))

    def rotate_to(self, deg, speed, log=None, every=0.05):
        """speed (deg/s) 로 deg 까지 돌림. log 가 있으면 every 초마다 (t, 각도, 병 안 g) 추가"""
        a0 = self.angle
        n = max(1, int(abs(deg - a0) / speed / TIMESTEP))
        k = max(1, int(every / TIMESTEP))
        for i in range(1, n + 1):
            self._set_angle(a0 + (deg - a0) * i / n)
            mujoco.mj_step(self.model, self.data)
            self.t += TIMESTEP
            if log is not None and i % k == 0:
                log.append((self.t, self.angle, self.inside_g()))
        self._set_angle(deg)

    def hold(self, sec, log=None, every=0.05):
        k = max(1, int(every / TIMESTEP))
        for i in range(1, int(sec / TIMESTEP) + 1):
            mujoco.mj_step(self.model, self.data)
            self.t += TIMESTEP
            if log is not None and i % k == 0:
                log.append((self.t, self.angle, self.inside_g()))

    # --- 측정 ---
    def _local(self):
        """자갈 위치를 병 좌표계로 (원점 = 잡는 점, z = 병 축 입구 쪽)"""
        p = self.data.xpos[self.gid0:self.gid0 + self.n] - self.PIVOT
        a = math.radians(self.angle)
        # 병은 월드 y축으로 a 만큼 돌아 있음 -> 반대로 돌림
        c, s = math.cos(a), math.sin(a)
        x = c * p[:, 0] - s * p[:, 2]
        z = s * p[:, 0] + c * p[:, 2]
        return x, p[:, 1], z

    def inside_mask(self):
        x, y, z = self._local()
        top = L_TOTAL - GRIP_H
        return (z < top) & (z > -GRIP_H - 0.005) & (x * x + y * y < R_BODY ** 2)

    def inside_g(self):
        """병 안에 남은 자갈 (g)"""
        return float(self.inside_mask().sum()) * self.m1

    def total_g(self):
        return self.n * self.m1

    def poured_g(self):
        return self.total_g() - self.inside_g()

    def robot_measure(self, noise_sd):
        """로봇이 힘으로 잰 '병 + 자갈' 무게 흉내 (g). 실제 차이 측정의 흔들림만 넣음"""
        return BOTTLE_EMPTY_G + self.inside_g() + self.rng.normal(0, noise_sd)
