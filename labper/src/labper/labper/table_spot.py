# -*- coding: utf-8 -*-
# ============================================================
# table_spot: 빈 통을 책상에 세워 다시 잡는 자리 고르기 (2026-12-17 사용자 요청, 가상 로봇 전용)
#   실제 로봇: 받은 통을 (0,3) 책상에 내려놓다 관절이 책상에 닿아 멈춤 (12:32 TCP Z 83.6 / 83 N, 14:41 Z 90.3 / 54 N).
#   그리퍼가 누운 자세(BODY_ROT, 받침에 넣는 자세와 같음)로 자리마다 TCP Z 를 바꿔 가며 가상 로봇을 보내고,
#   wipe_viz 와 같은 메쉬(그리퍼 rg2 + 손목·팔뚝 link_4~6)를 TF 로 옮겨 가장 낮은 점이 책상 윗면(TABLE_Z)에서 얼마나 뜨는지 잼.
#   -> 자리마다 "관절이 책상에서 margin 이상 뜨는 가장 낮은 TCP Z" (safe_z). 받침·병 상자(wipe_move.obstacles)와의 거리, J3 도 봄.
#   고르는 순서 (사용자): 1. 책상에 안 닿는 것 (safe_z 가 낮고 J3 한계 안) 2. 최소 이동 (받침 (1,3) 에서 가까운 곳)
# !! 가상 로봇에서만 돎 (실제 로봇이면 멈춤). 가상 로봇은 다른 PC 와 섞이지 않게 도메인을 따로 띄울 것 !!
# [실행] ros2 run labper table_spot              자리마다 재고 표로 보여 줌 (기록 logs/table_spot.csv)
#        ros2 run labper table_spot margin=15    관절이 책상에서 띄울 거리 (mm, 기본 10)
# [시험] ROS 없이: cd backend && python3 -m pytest tests/test_table_spot.py
# ============================================================
import math
import os
import sys
import time

TABLE_TOP = 25.77        # 책상 윗면 Z (mm) = wipe_move.TABLE_Z (손끝이 바닥에 닿는 TCP Z, 펜던트로 잰 값). wipe_viz 도 이 값을 책상 면으로 씀
Z_LIST = (160.0, 140.0, 125.0, 115.0, 108.0, 102.0, 96.0, 90.0)   # 자리마다 가 보는 TCP Z (높은 것부터. 닿으면 그 아래는 안 감)
SEAT_XY = (564.67, -221.91)     # 받침 자리 (handback seat_x, seat_y)
HOLDER_HALF, BOTTLE_HALF = 37.5, 31.65   # 받침(75) 반폭, 통(63.3) 반폭
GAP_MIN = 20.0           # 책상에 세운 통과 받침 상자 사이 가로 여유 (mm)
J3_MAX = 132.0           # handover 경로 검사와 같은 J3 한계


def candidates(near_only=False):
    """재 볼 자리 (이름, x, y). 격자 칸 가운데 중 비어 있는 곳 + 받침 (1,3) 둘레 중간 자리.
    빼는 곳: 컵 A (0,0) B (0,1) C (0,2), 받침 (1,3), 걸레 (2,0). near_only: 받침 둘레만 (12-17 첫 측정에서 받침 -X, +Y 쪽과
    2·3 줄은 J3 한계로 못 감 -> +X 쪽만 촘촘히)"""
    sx, sy = SEAT_XY
    near = [(f"받침 +X{d:g}", sx + d, sy) for d in (90.0, 100.0, 110.0, 120.0, 140.0, 160.0)]
    near += [(f"받침 +X{d:g} Y{e:+g}", sx + d, sy + e) for d in (100.0, 120.0) for e in (-30.0, 30.0)]
    if near_only:
        return near
    rows = {0: 717.55, 1: 567.55, 2: 417.55, 3: 267.55}
    cols = {0: 221.38, 1: 71.38, 2: -78.62, 3: -228.62}
    out = []
    for r, x in rows.items():
        for c, y in cols.items():
            if (r, c) in ((0, 0), (0, 1), (0, 2), (1, 3), (2, 0)):
                continue
            out.append((f"({r},{c})", x, y))
    for d in (100.0, 120.0):                                   # 받침에서 가로·세로로 이만큼 (최소 이동 후보)
        out += [(f"받침 -X{d:g}", sx - d, sy), (f"받침 +Y{d:g}", sx, sy + d)]
    return out + near


def holder_gap(x, y):
    """(x, y) 에 세운 통(사각 63.3)과 받침 상자(75) 사이 가로 거리 (mm, 축 정렬 상자로 봄)"""
    dx = abs(x - SEAT_XY[0]) - HOLDER_HALF - BOTTLE_HALF
    dy = abs(y - SEAT_XY[1]) - HOLDER_HALF - BOTTLE_HALF
    return math.hypot(max(dx, 0.0), max(dy, 0.0)) if (dx > 0 or dy > 0) else max(dx, dy)


def safe_z(samples, margin):
    """[(TCP Z, 관절 맨 아래가 책상에서 뜬 거리)] -> 뜬 거리가 margin 이 되는 TCP Z (두 점 사이 직선). 못 구하면 None.
    낮게 갈수록 뜬 거리가 줄어듦. 잰 것 중 가장 낮은 곳도 margin 이상이면 그 Z (더 아래는 안 잼)"""
    pts = sorted((z, c) for z, c in samples if c is not None)
    if not pts:
        return None
    for (z0, c0), (z1, c1) in zip(pts, pts[1:]):
        if c0 < margin <= c1:
            return z0 + (margin - c0) * (z1 - z0) / (c1 - c0) if c1 != c0 else z1
    if pts[0][1] >= margin:
        return pts[0][0]
    return None


def rank(rows):
    """고르기 (사용자 순서): 쓸 수 있는 자리(safe_z 있음, J3 한계 안, 받침과 GAP_MIN 이상) 중
    1. safe_z 가 낮은 것을 5 mm 단위로 묶어 앞에 (책상에 덜 닿음) 2. 받침에서 가까운 것 (최소 이동). 쓸 수 없는 자리는 뒤에"""
    def ok(r):
        return r["safe_z"] is not None and r["j3"] is not None and abs(r["j3"]) <= J3_MAX and r["gap"] >= GAP_MIN

    def key(r):
        return (0, round(r["safe_z"] / 5.0), r["dist"]) if ok(r) else (1, 0, r["dist"])
    out = sorted(rows, key=key)
    for r in out:
        r["ok"] = ok(r)
    return out


ARM_MESH = {"link_3": ["MF0609_3_0"], "link_4": ["MF0609_4_0", "MF0609_4_1"], "link_5": ["MF0609_5_0"], "link_6": ["MF0609_6_0"]}
# 12-17 실제와 맞춰 봄: (0,3) 에서 실제 로봇은 TCP 83.6 에서 관절이 책상에 닿음 (12:32, 83 N). 같은 관절값을 가상에 넣으면
# link_4 의 MF0609_4_1 조각 (링크 좌표 y 80~243 mm) 은 TCP 117 쯤에서 이미 책상 아래로 들어감 -> 실제와 안 맞음.
# 그 조각을 빼면 맨 아래는 link_5 (손목) 이고 TCP 약 85 에서 닿음 -> 실제 83.6 과 맞음. 그래서 기본은 "real" (그 조각 뺌)
REAL_SKIP = ("MF0609_4_1",)


def group(frame):
    """메쉬 프레임 -> 표에 보일 묶음 이름"""
    return "그리퍼" if frame.startswith("rg2_") else frame


def main():
    margin, mesh, near_only, given = 10.0, "real", False, None
    for a in sys.argv[1:]:
        k, _, v = a.partition("=")
        if k == "margin" and v:
            margin = float(v)
        elif k == "mesh" and v in ("real", "white", "collision"):
            mesh = v
        elif a == "near":
            near_only = True
        elif k == "joints" and v:                                   # 실제 기록의 관절값 하나를 가상에서 그대로 재 봄 (맞춰 보기)
            given = [float(t) for t in v.split(",")]
        elif k == "at" and v:                                       # TCP x,y,z (받침 자세) 하나를 재 봄
            given = ("at", [float(t) for t in v.split(",")])
        else:
            sys.exit("쓰는 법: table_spot [margin=10] [mesh=real|white|collision] [near] [joints=j1,...,j6]  (real = 실제와 맞춘 모양 (기본), white = 보이는 모양 그대로)")
    import numpy as np
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    import tf2_ros
    import DR_init
    from labper.robot_common import ROBOT_ID, stop_robot
    from labper.run_log import Log

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("table_spot", namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    screen = Log("table_spot")
    result, code = "오류", 1
    try:
        import DSR_ROBOT2 as dr
        from DR_common2 import posj, posx
        from labper import wipe_move, wipe_viz
        from labper.handover import BODY_ROT
        from labper.pour_move import A_J, POS_TOL, TCP_SIM, TCP_SIM_POS, TOOL, pos_gap
        from labper.robot_common import append_csv, dsr_set_mode, dsr_set_tcp, dsr_set_tool, r2
        for c in (dr._ros2_get_robot_system, dr._ros2_ikin, dr._ros2_fkin, dr._ros2_movej, dr._ros2_check_motion,
                  dr._ros2_get_solution_space, dr._ros2_config_create_tcp, dr._ros2_config_delete_tcp):
            while not c.wait_for_service(timeout_sec=2.0):
                print(f"기다리는 중: {c.srv_name}", flush=True)
        if dr.get_robot_system() == 0:
            raise RuntimeError("실제 로봇에는 쓰지 않음 (자리마다 책상 가까이 내려감). 가상 로봇으로 할 것")
        dsr_set_mode(node, 0)
        dr.del_tcp(TCP_SIM)
        if dr.add_tcp(TCP_SIM, TCP_SIM_POS) != 0 or dsr_set_tool(node, TOOL) != 0 or dsr_set_tcp(node, TCP_SIM) != 0:
            raise RuntimeError("가상 TCP 설정 실패")
        dsr_set_mode(node, 1)
        tf = tf2_ros.Buffer()
        tf2_ros.TransformListener(tf, node)
        from ament_index_python.packages import get_package_share_directory
        body = {f: v for f, v in wipe_viz.body_points().items() if f.startswith("rg2_")}     # 그리퍼 (rg2 STL)
        arm = os.path.join(get_package_share_directory("dsr_description2"), "meshes", "m0609_white" if mesh == "real" else f"m0609_{mesh}")
        for f, ms in ARM_MESH.items():
            ms = [m for m in ms if not (mesh == "real" and m in REAL_SKIP)]
            body[f] = np.vstack([wipe_viz.dae_points(os.path.join(arm, m + ".dae")) for m in ms])
        wipe_move.BOTTLES[(0, 2)] = (718.0, -79.0)                # full_process 와 같게 C 받침도 (걸레질 모형)
        obs = wipe_move.obstacles()
        obs.append(("받침(1,3) 실제 크기", (SEAT_XY[0], SEAT_XY[1], TABLE_TOP + 21.5), (37.5, 37.5, 21.5), 0.0))   # 사용자 12-17: 75 각, 높이 43
        sol = int(dr.get_solution_space(posj(A_J)))

        def spin(s):
            t0 = time.monotonic()
            while time.monotonic() - t0 < s:
                rclpy.spin_once(node, timeout_sec=0.05)

        def points():
            pts, who = [], []
            for f, v in body.items():
                t = tf.lookup_transform("base_link", f, rclpy.time.Time())
                p = t.transform.translation
                pts.append(v @ wipe_viz.quat_mat(t.transform.rotation).T + np.array([p.x, p.y, p.z]))
                who += [f] * len(v)
            return np.vstack(pts) * 1000.0, who

        if given and given[0] == "at":
            given = [float(v) for v in dr.ikin(posx([*given[1], *BODY_ROT]), sol, dr.DR_BASE)]
        if given:
            dr.movej(posj(given), vel=60, acc=120)
            spin(0.6)
            P, who = points()
            lows = {}
            for k, f in enumerate(who):
                lows[group(f)] = min(lows.get(group(f), 1e9), P[k, 2] - TABLE_TOP)
            tcp = [float(t) for t in dr.fkin(posj(given), dr.DR_BASE)]
            low = {g: P[[group(f) == g for f in who]][np.argmin(P[[group(f) == g for f in who]][:, 2])].round(0).tolist() for g in lows}
            print(f"관절 {given} -> TCP {[round(t, 1) for t in tcp]}", flush=True)
            off = 0
            for f, v in body.items():                               # 링크마다 맨 아래 점이 링크 좌표로 어디인지
                i = off + int(np.argmin(P[off:off + len(v), 2]))
                print(f"   {f}: 맨 아래 점 링크 좌표 {(v[i - off] * 1000).round(0).tolist()} mm", flush=True)
                off += len(v)
            for g, v in sorted(lows.items(), key=lambda t: t[1]):
                print(f"   {g}: 책상에서 {v:+.1f} mm, 맨 아래 점 {low[g]}", flush=True)
            for oname, cxyz, h, ex in obs:                         # 받침·병 상자마다, 몸의 묶음마다 가장 가까운 거리 (- 면 겹침)
                d = np.abs(P - np.array(cxyz)) - np.array(h)
                dd = np.where((d <= 0).all(axis=1), d.max(axis=1), np.linalg.norm(np.maximum(d, 0.0), axis=1))
                per = {}
                for k, f in enumerate(who):
                    per[group(f)] = min(per.get(group(f), 1e9), float(dd[k]))
                print(f"   {oname}: " + " ".join(f"{g} {v:+.0f}" for g, v in sorted(per.items(), key=lambda t: t[1])[:3]), flush=True)
            return
        spots = candidates(near_only)
        print(f"자리 {len(spots)} 곳 x TCP Z {len(Z_LIST)} 개. 그리퍼 자세 {BODY_ROT} (받침에 넣는 자세), 책상 윗면 Z {TABLE_TOP:g}, 팔 메쉬 {mesh}", flush=True)
        rows = []
        for name, x, y in spots:
            samples, j3, low_who, near_obs = [], None, "", 1e9
            for z in Z_LIST:
                pose = [x, y, z, *BODY_ROT]
                try:
                    q = [float(v) for v in dr.ikin(posx(pose), sol, dr.DR_BASE)]
                except Exception:
                    q = None
                if q is None or pos_gap(dr.fkin(posj(q), dr.DR_BASE), pose) > POS_TOL:
                    print(f"   {name} Z {z:g}: 못 감", flush=True)
                    break
                if abs(q[2]) > J3_MAX + 4.0:                          # 한계를 많이 넘으면 더 내려가 보지 않음
                    print(f"   {name} Z {z:g}: J3 {q[2]:.1f}° (한계 {J3_MAX:g})", flush=True)
                    j3 = q[2]
                    break
                dr.movej(posj(q), vel=60, acc=120)                 # 가상 로봇 (실제면 위에서 멈춤)
                spin(0.6)                                          # TF 가 따라오게
                P, who = points()
                i = int(np.argmin(P[:, 2]))
                clear = float(P[i, 2]) - TABLE_TOP
                here = 1e9
                for oname, cxyz, h, ex in obs:                     # 받침·병 상자와 가장 가까운 거리
                    d = np.abs(P - np.array(cxyz)) - np.array(h)
                    dd = np.where((d <= 0).all(axis=1), d.max(axis=1), np.linalg.norm(np.maximum(d, 0.0), axis=1))
                    here = min(here, float(dd.min()))
                near_obs = min(near_obs, here)
                samples.append((z, clear))
                j3, low_who = q[2], who[i]
                lows = {}
                for k, f in enumerate(who):
                    g = group(f)
                    lows[g] = min(lows.get(g, 1e9), P[k, 2] - TABLE_TOP)
                each = " ".join(f"{g} {v:+.0f}" for g, v in sorted(lows.items(), key=lambda t: t[1]))
                print(f"   {name} TCP Z {z:5.1f}: 맨 아래 {group(who[i])} (책상에서 {clear:+6.1f} mm) | {each} | 받침·병과 {here:.0f} mm | J3 {q[2]:6.1f}°",
                      flush=True)
                if clear < 0:
                    break
            sz = safe_z(samples, margin)
            rows.append({"name": name, "x": x, "y": y, "safe_z": sz, "j3": j3, "low": low_who, "gap": holder_gap(x, y),
                         "dist": math.hypot(x - SEAT_XY[0], y - SEAT_XY[1]), "near_obs": near_obs, "samples": samples})
            if dr.get_robot_system() == 0:                          # 혹시 실제 로봇으로 바뀌었으면 멈춤
                raise RuntimeError("실제 로봇으로 바뀜")
        ranked = rank(rows)
        print(f"\n관절이 책상에서 {margin:g} mm 뜨는 가장 낮은 TCP Z (낮을수록 좋음). 쓸 수 있는 자리부터, 같은 높이면 받침에 가까운 순", flush=True)
        print(" 순 | 자리          |   x    |   y    | safe Z | J3     | 받침과 | 받침에서 | 맨 아래 링크 | 몸이 받침·병과", flush=True)
        for k, r in enumerate(ranked, 1):
            sz = f"{r['safe_z']:6.1f}" if r["safe_z"] is not None else "   -  "
            j3 = f"{r['j3']:6.1f}" if r["j3"] is not None else "   -  "
            print(f" {k:2d} | {r['name']:12s} | {r['x']:6.1f} | {r['y']:6.1f} | {sz} | {j3} | {r['gap']:5.0f}  | {r['dist']:6.0f}   | "
                  f"{group(r['low'])} | {r['near_obs']:.0f}{'' if r['ok'] else '  (못 씀)'}", flush=True)
            append_csv("table_spot.csv", {"시각": time.strftime("%Y-%m-%d %H:%M:%S"), "margin": margin, "메쉬": mesh, "자리": r["name"], "x": r2(r["x"]),
                                          "y": r2(r["y"]), "safe_z": r2(r["safe_z"]), "J3": r2(r["j3"]), "받침과(mm)": r2(r["gap"]),
                                          "받침에서(mm)": r2(r["dist"]), "맨 아래": r["low"], "쓸 수 있음": int(r["ok"]),
                                          "잰 값": " ".join(f"{z:g}:{c:.1f}" for z, c in r["samples"])})
        result, code = "완료", 0
    except (KeyboardInterrupt, EOFError):
        print("\n중단", flush=True)
        result = "중단"
        stop_robot(node)
    except Exception as e:
        print(f"\n오류로 멈춤: {e}", flush=True)
        screen.error(e)
        stop_robot(node)
    finally:
        screen.close(result)
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
