# -*- coding: utf-8 -*-
# ============================================================
# cup_shape: 붓는 컵의 치수와 놓는 자리 (2026-12-15 사용자: 로봇이 잡아 붓는 통을 병 -> 컵으로, B 자리 받침에 꽂음)
#   컵 치수를 바꾸면 이 파일만 고치고  python3 cup_shape.py  로 meshes/cup.stl 을 다시 만든 뒤 빌드할 것
#   (urdf/cup.urdf 의 원통 = 부딪힘 모양은 손으로 같이 고침)
# ============================================================
import math
import os
import struct

# --- 컵 (mm, 사용자 알림) ---
CUP_H, CUP_D0, CUP_D1 = 95.0, 55.0, 78.0      # 높이, 밑 지름, 맨 위 지름 (바깥)
CUP_WALL = 2.0                                # 벽·바닥 두께. 어림
# --- 놓는 자리 ---
SITE = "B"                                    # pour_move 의 B_X 자리 (격자 (0,1))
CUP_XY = (717.55, 71.38)                      # 컵 가운데 = pour_move.B_X 의 X, Y

GRIP_DOWN = 40.0                              # 병 잡던 높이(Z 104.7)보다 이만큼 아래를 잡음 (사용자)
GRIP_N = 25.0                                 # 잡는 힘 (12-17 21:05 사용자: 30 -> 25. 컵이 가벼워진 뒤(자갈 100~135 g) 잡은 폭이 8 mm 줄어 멈춤 6 번, 벽이 눌리는 것으로 보임 (확인 안 됨). 12-15 cup_grip 으로 20, 12-16 사용자: 30. RG2 최대 40)
CUP_G = 18.0                                  # 빈 컵 무게 (g, 사용자가 알려 줌, 12-15)
GRIP_TO_LIP = 45.0                            # 잡은 손가락 가운데 ~ 컵 입구 (사용자가 잰 값, 12-15)
CUP_BOTTOM_Z = 104.70 - GRIP_DOWN - (CUP_H - GRIP_TO_LIP)   # 그래서 컵 바닥 Z = 14.7


def cup_d(h):
    """바닥에서 h mm 높이의 컵 바깥 지름"""
    return CUP_D0 + (CUP_D1 - CUP_D0) * h / CUP_H


def triangles(n=96):
    """속이 빈 컵 겉면 삼각형 (mm, 원점 = 바닥 가운데, +Z 위)"""
    ro0, ro1, w = CUP_D0 / 2, CUP_D1 / 2, CUP_WALL
    ri0, ri1 = cup_d(w) / 2 - w, ro1 - w
    # 옆에서 본 모양을 한 바퀴 돌림: 바닥 가운데 -> 바깥 아래 -> 바깥 위 -> 안쪽 위 -> 안쪽 아래 -> 안쪽 바닥 가운데
    prof = [(0.0, 0.0), (ro0, 0.0), (ro1, CUP_H), (ri1, CUP_H), (ri0, w), (0.0, w)]

    def p(r, z, i):
        a = 2 * math.pi * (i % n) / n
        return (r * math.cos(a), r * math.sin(a), z)
    out = []
    for (r0, z0), (r1, z1) in zip(prof, prof[1:]):
        for i in range(n):
            a, b, c, d = p(r0, z0, i), p(r0, z0, i + 1), p(r1, z1, i + 1), p(r1, z1, i)
            if r0 > 0:
                out.append((a, b, c))
            if r1 > 0:
                out.append((a, c, d))
    return out


def write_stl(path):
    """이진 STL (단위 m)"""
    tri = triangles()
    with open(path, "wb") as f:
        f.write(b"labper cup".ljust(80, b" ") + struct.pack("<I", len(tri)))
        for a, b, c in tri:
            u, v = [q - p for p, q in zip(a, b)], [q - p for p, q in zip(a, c)]
            n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]]
            s = math.sqrt(sum(x * x for x in n)) or 1.0
            f.write(struct.pack("<12fH", *(x / s for x in n), *(x / 1000.0 for p in (a, b, c) for x in p), 0))


if __name__ == "__main__":
    out = os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "meshes", "cup.stl")
    write_stl(out)
    print("만듦:", os.path.normpath(out))
