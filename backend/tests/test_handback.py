# -*- coding: utf-8 -*-
# 빈 통 받기·끼우기 (handback) 단위 시험. ROS·로봇 없이 돈다.
#   cd backend && python3 -m pytest tests/test_handback.py -q   (ws 를 source 해 labper 를 불러올 수 있어야 함, 없으면 건너뜀)
import math

import pytest

hb = pytest.importorskip("labper.handback")
handover = pytest.importorskip("labper.handover")

P0 = dict(hb.DEFAULTS, put="holder", regrip=1)              # 책상에서 다시 잡는 예전 방식 시험
PT = dict(hb.DEFAULTS)                        # 기본: 책상에 두고 끝 (12-17 17:07 사용자)
PD = dict(hb.DEFAULTS, put="holder")          # 책상에 안 놓고 바로 받침에 넣음 (12-17 16:57 사용자)
SEAT = [567.55, -228.62, 120.0, 90.0, 90.0, 90.0]


# ------------------------------------------------------------
# 모양·자세
# ------------------------------------------------------------
def test_place_poses():
    pp = hb.place_poses(SEAT, P0)
    assert pp["seat_z"] == SEAT[2]
    assert pp["start"][2] == pytest.approx(SEAT[2] + hb.HOLE_DEPTH + P0["approach"]) and pp["start"][:2] == SEAT[:2]
    assert pp["down"][2] == pytest.approx(SEAT[2] - hb.PRESS_MM)
    assert pp["start2"] == pp["start"] and pp["down2"] == pp["down"]      # 기본: 다시 넣을 때도 같은 자리 (shift_x 0)
    pp5 = hb.place_poses(SEAT, dict(P0, shift_x=5.0))
    assert pp5["start2"][0] == pytest.approx(SEAT[0] + 5.0) and pp5["start2"][1] == SEAT[1]
    assert pp["floor_grip"][2] == pytest.approx(SEAT[2] - 13.0)            # 받침 바닥 두께만큼 낮게 = 같은 높이를 잡음
    assert pp["floor_grip"][:2] == [P0["floor_x"], P0["floor_y"]]
    for k in ("start", "down", "start2", "down2", "floor_start", "floor_down", "floor_grip"):
        assert pp[k][3:] == SEAT[3:]                                       # 그리퍼 방향은 그대로


def test_depth_in():
    assert hb.depth_in(SEAT[2] + 30.0, SEAT[2]) == 0.0                    # 입구에서 멈춤
    assert hb.depth_in(SEAT[2], SEAT[2]) == pytest.approx(30.0)
    assert hb.depth_in(SEAT[2] + 100.0, SEAT[2]) == 0.0


def test_insert_heights():
    start, seat = hb.insert_heights(120.0, 30.0, 10.0)
    assert (start, seat) == (160.0, 120.0)


# ------------------------------------------------------------
# 넛지 판단
# ------------------------------------------------------------
def feed(judge, forces, dt=0.1):
    """forces 를 dt 마다 넣고 결과 목록"""
    return [judge.update(k * dt, f) for k, f in enumerate(forces)]


Q, PUSH = [0.0, 0.0, 0.0], [8.0, 0.0, 0.0]


def test_tap_counts_only_push_and_let_go():
    j = hb.NudgeJudge(Q, "tap", need=6.0, tap_max=1.5)
    res = feed(j, [Q] * 5 + [PUSH] * 4 + [Q] * 3)
    assert res.count("nudge") == 1 and res.index("nudge") == 9   # 뗀 순간
    assert j.peak == pytest.approx(8.0)


def test_tap_ignores_bump_and_lean():
    j = hb.NudgeJudge(Q, "tap", need=6.0, tap_max=1.5)
    assert "nudge" not in feed(j, [Q, PUSH, Q, Q])               # 한 번 튄 것
    j = hb.NudgeJudge(Q, "tap", need=6.0, tap_max=1.5)
    assert "nudge" not in feed(j, [PUSH] * 30 + [Q])             # 3 초 기댐
    j = hb.NudgeJudge(Q, "tap", need=6.0, tap_max=1.5)
    assert "nudge" not in feed(j, [PUSH, PUSH, [4.0, 0.0, 0.0]])  # 반 아래로 안 내려옴 (4 >= 3)


def test_push_mode_fires_while_pushing():
    j = hb.NudgeJudge(Q, "push", need=6.0, hold=0.3)
    res = feed(j, [Q, Q] + [PUSH] * 6)
    assert res.index("nudge") == 5                               # 0.2 초부터 밀어 0.3 초 이어진 0.5 초
    j = hb.NudgeJudge(Q, "push", need=6.0, hold=0.3)
    assert "nudge" not in feed(j, [PUSH, PUSH, Q, PUSH, PUSH, Q])


def test_base_offset_and_direction():
    """기준이 0 이 아니어도 (빈 통·그리퍼 무게) 차이만 봄, 어느 방향으로 밀어도 셈"""
    base = [0.5, -0.3, -1.2]
    j = hb.NudgeJudge(base, "tap", need=6.0)
    side = [base[0], base[1] - 7.0, base[2]]
    assert "nudge" in feed(j, [base, side, side, base])
    j = hb.NudgeJudge(base, "tap", need=6.0)
    assert "nudge" not in feed(j, [[v + 2.0 for v in base]] * 10)


def test_timeout_once():
    j = hb.NudgeJudge(Q, "tap", timeout=1.0)
    res = feed(j, [Q] * 30)
    assert res.count("timeout") == 1 and "nudge" not in res


def test_judge_rejects_key_mode():
    with pytest.raises(ValueError):
        hb.NudgeJudge(Q, "key")


def test_fake_nudge_auto_plan_only_tap_counts():
    fake = hb.FakeNudge(push_dir=(0.3, -1.0, 0.0), seed=1)
    plan = list(hb.AUTO_PLAN)
    j = hb.NudgeJudge([0.0, 0.0, 0.0], "tap", need=6.0)
    hit = None
    for k in range(120):
        t = k * 0.1
        while plan and t >= plan[0][0]:
            fake.put(plan.pop(0)[1], t)
        if j.update(t, fake.read(t)) == "nudge":
            hit = t
            break
    tap_t = [t for t, kind in hb.AUTO_PLAN if kind == "tap"][0]
    assert hit is not None and tap_t < hit <= tap_t + 0.6


def test_steady_vec():
    calm = iter([[[0.1, 0.0, -1.0]] * 8, [[0.2, 0.0, -1.0]] * 8])
    assert hb.steady_vec(lambda: next(calm)) == pytest.approx([0.15, 0.0, -1.0])
    drift = iter([[[float(k), 0.0, 0.0]] * 8 for k in range(20)])
    assert hb.steady_vec(lambda: next(drift), tries=5) is None
    with pytest.raises(RuntimeError):
        hb.steady_vec(lambda: [])


# ------------------------------------------------------------
# 동작 순서 (흉내 낸 로봇)
# ------------------------------------------------------------
class FakeIO:
    """handback.RobotIO 흉내. 시간도 흉내 (sleep 만큼 now 가 감)"""

    LIMIT = 600.0                           # 흉내 시간 한계 (초): 넛지가 안 오면 receive 는 계속 기다리므로 시험이 멈추지 않게

    def __init__(self, real=False, grips=None, stops=None, nudge_at=3.0, nudge_plan=None, push_dir=None, switch=None):
        self.real, self.t, self.log, self.moves = real, 0.0, [], []
        self.grips = list(grips or [(63.3, True)])
        self.stops = list(stops or [])      # 내려갈 때마다 멈춘 Z (차례대로). 다 쓰면 목표까지 감
        self.z, self.opened, self.downs, self.closes = None, [], [], 0
        self.fake = hb.FakeNudge(push_dir=push_dir or SIDE, seed=2)
        self.switch = list(switch or [False])      # 닫기 전 스위치 눌림 (차례대로)
        self.plan = list(nudge_plan if nudge_plan is not None else [(nudge_at, "tap")])
        self.t_force = None
        self.vs, self.softs = [], []

    def step(self, name, fn):
        self.log.append(name)
        fn()

    def phase(self, text):
        pass

    def line(self, pose, kind):
        self.moves.append((kind, list(pose)))
        self.z = pose[2]

    def joint_to(self, name):
        self.moves.append(("joint", name))
        if name == "up":
            self.z = POSES["up"][2]

    def descend(self, pose, stop_n, v=None, soft=False):
        self.downs.append(list(pose))
        self.softs.append((soft, stop_n))
        self.vs.append(v)
        self.moves.append(("down", list(pose)))
        z = self.stops.pop(0) if self.stops else pose[2]
        self.z = z
        return z, z > pose[2] + 0.1

    def force(self):
        if self.t_force is None:
            self.t_force = self.t
        while self.plan and self.t - self.t_force >= self.plan[0][0]:
            self.fake.put(self.plan.pop(0)[1], self.t)
        return self.fake.read(self.t)

    def open(self, w):
        self.opened.append(w)

    def switch_pushed(self):
        return self.switch.pop(0) if len(self.switch) > 1 else self.switch[0]

    def close(self):
        self.closes += 1
        return self.grips.pop(0) if len(self.grips) > 1 else self.grips[0]

    def wait_key(self):
        self.log.append("(Enter)")

    def sleep(self, s):
        self.t += s
        if self.t > self.LIMIT:
            raise TimeoutError(f"흉내 시간 {self.LIMIT:g} 초 넘음 (넛지를 못 알아봄)")

    def now(self):
        return self.t


HAND = [268, -550, 450, 40, 90, 90]                 # 툴 Z = 바닥 (cos40, sin40, 0) 가로
TOOL_Z = [math.cos(math.radians(40)), math.sin(math.radians(40)), 0.0]
SIDE = [-TOOL_Z[1], TOOL_Z[0], 0.0]                   # 가로이면서 그리퍼 안쪽과 수직 (손가락 쪽)
POSES = {"hand": HAND, "back": [300, -260, 430, 40, 90, 90], "up": SEAT[:2] + [360.0] + SEAT[3:], "seat": SEAT}
RIM = SEAT[2] + hb.HOLE_DEPTH            # 통 바닥이 구멍 입구(받침 윗면)에 걸려 멈춘 TCP Z


def test_tool_z_of():
    assert hb.tool_z_of(HAND) == pytest.approx(TOOL_Z, abs=1e-9)


def test_drop_dirs():
    assert hb.drop_dirs([3.0, 4.0, 5.0], [(0, 0, 1)]) == pytest.approx([3.0, 4.0, 0.0])
    assert hb.drop_dirs([1.0, 1.0, 1.0], [(0, 0, 2), (1, 0, 1)]) == pytest.approx([0.0, 1.0, 0.0])   # 수직 아니어도
    assert hb.drop_dirs([1.0, 2.0, 3.0], []) == [1.0, 2.0, 3.0]


def tap_with(direction, mode="side"):
    j = hb.NudgeJudge(Q, "tap", need=6.0, ignore=hb.ignore_dirs(mode, TOOL_Z))
    f = [8.0 * v for v in direction]
    return "nudge" in feed(j, [Q, f, f, f, Q])


def test_side_counts_only_sideways():
    assert tap_with(SIDE)                                        # 옆으로 밂: 셈
    assert not tap_with(TOOL_Z)                                  # 그리퍼 안쪽으로 밂 (스위치 눌림 위험): 안 셈
    assert not tap_with([-v for v in TOOL_Z])                    # 바깥으로 당김: 안 셈
    assert not tap_with([0.0, 0.0, 1.0])                         # 위로 듦 (받쳐 들면 놓기와 겹침): 안 셈
    assert tap_with([s + 0.3 * z for s, z in zip(SIDE, TOOL_Z)])  # 조금 비스듬해도 옆 성분이 크면 셈
    assert tap_with(TOOL_Z, "xy") and not tap_with([0.0, 0.0, 1.0], "xy")
    assert tap_with([0.0, 0.0, 1.0], "all")


TABLE = SEAT[2] - hb.FLOOR                # 테이프 높이로 쥐었을 때 책상에 닿는 TCP Z


def test_receive_sim_full_sequence():
    io = FakeIO(nudge_plan=[(3.0, "bump"), (4.0, "tap")])
    out = hb.receive(io, P0, POSES)
    assert out["receive"] == "완료" and out["tries"] == 1 and out["insert"] == "1번에"
    assert out["nudge_peak"] > P0["nudge_n"]
    pp = hb.place_poses(SEAT, P0)
    # 최소 궤적 (12-17 사용자): 사람 쪽 -> 바로 책상 자리 위 -> 세워 다시 잡고 입구 높이로 들어 옆 받침 입구 위 -> 넣기 -> 통 위로
    assert io.moves == [("hand_slow", POSES["back"]), ("joint", "table"), ("down", pp["floor_down"]),
                        ("open_slow", pp["floor_grip"]), ("lift", pp["floor_hi"]), ("near", pp["start"]),
                        ("down", pp["down"]), ("open_slow", hb.with_z(SEAT, SEAT[2] + hb.NEAR_UP)),
                        ("open_free", pp["leave"])]
    assert io.closes == 2
    assert max(p[2] for k, p in io.moves if k not in ("joint", "hand_slow")) <= pp["leave"][2]   # 통 위 LIFT 로 안 올라감
    assert io.opened[0] == P0["open_w"] and io.opened.count(pytest.approx(63.3 + 10.0)) == 2


def test_table_any_grip_height():
    """테이프 없이: 맨 위를 쥐어도 바닥이 안 닿는 높이에서, 관절이 책상에 안 닿는 데까지 힘을 보며 내려감"""
    pp = hb.place_poses(SEAT, P0)
    assert pp["floor_grip"][2] == pytest.approx(TABLE)
    assert pp["floor_start"][2] >= hb.TABLE_TCP + hb.BOTTLE_H        # 통 맨 위를 쥐어도 (TCP - 바닥 <= 200) 책상보다 위
    assert pp["floor_down"][2] == pytest.approx(hb.FLOOR_SAFE_Z)
    assert pp["floor_down"][2] >= hb.ARM_TABLE_TCP + 15.0             # 12-17 12:32 관절이 책상에 닿은 높이보다 넉넉히 위에서 멈춤
    assert pp["floor_down"][2] <= pp["floor_grip"][2]                 # 다시 잡는 높이를 쥐었으면 닿음
    assert pp["floor_start"][2] < POSES["up"][2] + 20.0


def test_floor_hi_and_leave():
    pp = hb.place_poses(SEAT, P0)
    assert pp["floor_hi"][2] == pp["start"][2] and pp["floor_hi"][:2] == [P0["floor_x"], P0["floor_y"]]
    # 다시 잡은 통 바닥이 받침 윗면보다 approach 만큼 위 (받침에 앉았을 때 TCP - 바닥 = seat_z - 구멍 바닥)
    assert pp["floor_hi"][2] - pp["floor_grip"][2] == pytest.approx(hb.HOLDER_H + P0["approach"])
    assert pp["leave"][:2] == SEAT[:2] and pp["leave"][2] == pytest.approx(hb.SEATED_TOP_Z + hb.LEAVE_CLEAR)
    assert hb.SEATED_R == pytest.approx(44.76, abs=0.01)             # 사각 통 대각 반지름


def test_receive_leave_to_given_pose():
    high = SEAT[:2] + [520.0] + SEAT[3:]
    io = FakeIO()
    hb.receive(io, P0, dict(POSES, leave=high))
    assert io.moves[-2:] == [("open_slow", hb.with_z(SEAT, SEAT[2] + hb.NEAR_UP)), ("open_free", high)]   # 한 번에 높은 곳으로


def test_receive_no_regrip_goes_over_seat():
    io = FakeIO()
    out = hb.receive(io, dict(P0, regrip=0), POSES)
    pp = hb.place_poses(SEAT, P0)
    assert out["insert"] == "1번에" and io.moves[1:4] == [("joint", "up"), ("near", pp["high"]), ("down", pp["start"])] and io.closes == 1


def test_table_descend_uses_table_v():
    io = FakeIO(stops=[TABLE + 80.0])                              # 윗쪽을 쥠
    out = hb.receive(io, P0, POSES)
    assert io.vs == [P0["table_v"], None] and out["table_off"] == pytest.approx(80.0)


def test_receive_table_off_printed():
    io = FakeIO(stops=[TABLE + 26.0])                             # 테이프보다 26 mm 위를 쥐어 책상에 일찍 닿음
    out = hb.receive(io, P0, POSES)
    assert out["table_off"] == pytest.approx(26.0) and out["insert"] == "1번에"


def test_receive_real_table_not_touched_keeps_holding():
    io = FakeIO(real=True, stops=[hb.FLOOR_SAFE_Z])                           # 끝까지 내려가도 힘으로 안 멈춤
    out = {}
    with pytest.raises(hb.TableMiss, match="책상에 닿지 않음"):
        hb.receive(io, dict(P0, rehand=0), POSES, out=out)                    # 다시 건네지 않으면 잡은 채 멈춤
    assert out["insert"] == "책상에 안 닿음" and io.closes == 1
    assert io.opened == [P0["open_w"]]                            # 받기 전 벌린 것 말고는 안 벌림


def test_receive_grip_height_off_still_counts():
    io = FakeIO(stops=[TABLE, SEAT[2] + 8.0])                     # 다시 잡은 뒤에도 8 mm 일찍 닿음 (22 mm 들어감)
    out = hb.receive(io, P0, POSES)
    assert out["insert"] == "1번에" and out["attempts"] == [22.0]


def test_receive_retry_regrips_on_table_then_in():
    io = FakeIO(stops=[TABLE, RIM, TABLE])                        # 다시 잡은 뒤 첫 번은 입구에 걸림 -> 책상에서 다시 잡아 넣으면 들어감
    out = hb.receive(io, P0, POSES)
    pp = hb.place_poses(SEAT, P0)
    assert out["insert"] == "다시 잡아 2번째" and out["attempts"] == [0.0, pytest.approx(32.0)]
    assert io.downs == [pp["floor_down"], pp["down"], pp["floor_down"], pp["down2"]] and io.closes == 3
    i = [k for k, p in io.moves].index("down", 6)                 # 첫 넣기
    assert io.moves[i + 1:i + 4] == [("slow", pp["start"]), ("near", pp["floor_hi"]),
                                     ("down", pp["floor_down"])]   # 입구 높이 그대로 책상 자리로 가서 바로 세움
    j = [k for k, p in io.moves].index("open_slow", i)
    assert io.moves[j + 1:j + 3] == [("lift", pp["floor_hi"]), ("near", pp["start2"])]


def test_receive_retry_with_shift():
    io = FakeIO(stops=[TABLE, RIM, TABLE])
    out = hb.receive(io, dict(P0, shift_x=5.0), POSES)
    pp = hb.place_poses(SEAT, dict(P0, shift_x=5.0))
    assert out["insert"] == "다시 잡아 2번째" and io.downs[-1] == pp["down2"]
    assert pp["down2"][0] - pp["down"][0] == pytest.approx(5.0)


def test_receive_gives_up_holding_bottle():
    io = FakeIO(stops=[TABLE, RIM, TABLE, RIM])
    out = {}
    with pytest.raises(RuntimeError, match="넣지 못함 \\(2 번\\)"):
        hb.receive(io, dict(P0, retry=1), POSES, out=out)
    assert out["insert"] == "못 넣음" and len(io.downs) == 4 and io.closes == 3
    assert io.opened[-1] == pytest.approx(63.3 + 10.0)            # 마지막에 연 것은 책상에서 놓을 때 (그 뒤 다시 잡고 안 놓음)
    assert io.moves[-1] == ("slow", hb.place_poses(SEAT, P0)["start2"])   # 입구 위에서 멈춤


def test_receive_retry_twice():
    io = FakeIO(stops=[TABLE, RIM, TABLE, RIM, TABLE])
    out = hb.receive(io, dict(P0, retry=2), POSES)
    assert out["insert"] == "다시 잡아 3번째" and io.closes == 4


def test_receive_no_retry():
    io = FakeIO(stops=[TABLE, RIM])
    out = {}
    with pytest.raises(RuntimeError, match="넣지 못함 \\(1 번\\)"):
        hb.receive(io, dict(P0, retry=0), POSES, out=out)
    assert len(io.downs) == 2 and io.closes == 2


LOW = SEAT[:2] + [104.7] + SEAT[3:]           # 실제 받침 높이
PLOW = dict(POSES, seat=LOW)


def grip_at(h):
    """그리퍼가 통 바닥에서 h mm 를 쥐었을 때 (앉아서 멈추는 Z, 받침 윗면에 걸려 멈추는 Z)"""
    return hb.TABLE_TCP + hb.FLOOR + h, hb.TABLE_TCP + hb.HOLDER_H + h


@pytest.mark.parametrize("stop, word", [(180.0, "책상에 둠"), (hb.FLOOR_SAFE_Z, "책상에 둠 (안 닿은 채 놓음)")])
def test_table_put_ends_there(stop, word):
    """기본: 책상 자리에 내려놓고 (안 닿아도 끝 높이에서) 벌린 뒤 똑바로 위로. 다시 잡거나 받침에 안 감"""
    assert PT["put"] == "table"
    pp = hb.place_poses(LOW, PT)
    io = FakeIO(real=True, stops=[stop])
    out = hb.receive(io, PT, PLOW)
    assert out["insert"] == word and out["receive"] == "완료" and out["rehand"] == 0
    assert io.moves == [("hand_slow", POSES["back"]), ("joint", "table"), ("down", pp["floor_down"]), ("open_slow", pp["leave"])]
    assert io.closes == 1 and len(io.opened) == 2 and io.softs[0][0] is False
    assert pp["leave"][:2] == pp["floor_down"][:2] and pp["leave"][2] >= hb.TABLE_TCP + hb.BOTTLE_H + 50.0


def test_table_put_goes_up_first_then_to_given_pose():
    high = LOW[:2] + [520.0] + LOW[3:]
    io = FakeIO()
    hb.receive(io, PT, dict(PLOW, leave=high))
    assert io.moves[-2:] == [("open_slow", hb.place_poses(LOW, PT)["leave"]), ("open_free", high)]


def test_wipe_avoids_the_bottle_left_on_the_table():
    pytest.importorskip("labper.full_process")
    from labper import wipe_move
    assert wipe_move.BOTTLES[(0, 3)] == (PT["pick_x"], PT["pick_y"])      # 12-17 저녁: 책상에 안 두고 빈 통이 서 있던 2 cm 받침을 피함


def test_default_never_goes_to_table():
    """기본: 사람 쪽 -> 통 위 -> 받침 위 -> 넣기. 못 넣어도 책상에 안 가고 그리퍼도 안 엶"""
    assert PD["regrip"] == 0
    pp = hb.place_poses(LOW, PD)
    io = FakeIO(real=True, stops=[pp["start"][2], grip_at(74)[1], grip_at(74)[0]])
    out = hb.receive(io, PD, PLOW)
    assert out["insert"] == "2번째" and io.closes == 1 and len(io.opened) == 2      # 받기 전, 넣은 뒤
    assert io.downs == [pp["start"], pp["down"], pp["down"]] and [x[0] for x in io.softs] == [False, True, True]
    assert all(p[:2] != [PD["floor_x"], PD["floor_y"]] for k, p in io.moves if k != "joint")
    assert not any("책상" in n for n in io.log)


@pytest.mark.parametrize("h", [56, 65, 74, 83])
def test_default_tells_seated_from_rim(h):
    pp = hb.place_poses(LOW, PD)
    seated, rim = grip_at(h)
    assert hb.depth_in(max(seated, pp["down"][2]), pp["seat_z"]) >= PD["in_min"]
    assert hb.depth_in(rim, pp["seat_z"]) < PD["in_min"] and rim < pp["start"][2]


def test_default_gives_up_holding():
    pp = hb.place_poses(LOW, PD)
    io = FakeIO(real=True, stops=[pp["start"][2]] + [grip_at(74)[1]] * 3)
    out = {}
    with pytest.raises(RuntimeError, match="넣지 못함"):
        hb.receive(io, dict(PD, retry=2), PLOW, out=out)
    assert io.opened == [PD["open_w"]] and io.moves[-1] == ("slow", pp["start"])        # 잡은 채 입구 위


def test_default_gripped_too_high_hands_back():
    pp = hb.place_poses(LOW, PD)
    assert pp["high"][2] >= grip_at(hb.BOTTLE_H)[1]                                     # 맨 위를 쥐어도 받침보다 위에서 시작
    io = FakeIO(real=True, stops=[pp["start"][2] + 60.0, pp["start"][2], grip_at(70)[0]], nudge_plan=[(3.0 + 40.0 * k, "tap") for k in range(8)])
    out = hb.receive(io, PD, PLOW)
    assert out["rehand"] == 1 and out["insert"] == "1번에" and out["receive"] == "완료"
    i = io.moves.index(("joint", "back"))
    assert io.moves[i - 1] == ("lift", POSES["up"])


def test_receive_regrip_fails_opens():
    io = FakeIO(stops=[TABLE], grips=[(63.3, True), (0.0, False)])
    out = {}
    with pytest.raises(RuntimeError, match="다시 잡지 못함"):
        hb.receive(io, P0, POSES, out=out)
    assert io.opened[-1] == P0["open_w"] and out["insert"] == "다시 잡기 실패"
    assert len(io.downs) == 1                                     # 받침에는 안 감


def test_open_moves_only_after_open():
    """open_ 이동은 그리퍼를 벌린 뒤에만 (쥔 채 open_ 으로 가면 놓쳐도 모름)"""
    io = FakeIO(stops=[TABLE])
    hb.receive(io, P0, POSES)
    seq = [k for k, p in io.moves]
    first = seq.index("open_slow")
    assert seq[first - 1] == "down" and io.opened[1] == pytest.approx(63.3 + 10.0)   # 책상에 세운 뒤 벌리고 나서 옮김
    last = len(seq) - 1 - seq[::-1].index("open_slow")
    assert seq[last - 1] == "down" and len(io.opened) == 3


def test_receive_waits_for_nudge_before_closing():
    io = FakeIO(nudge_at=20.0)
    hb.receive(io, P0, POSES)
    assert io.t >= 20.0                                         # 넛지 전에는 안 닫음


def test_receive_keeps_waiting_without_nudge():
    io = FakeIO(nudge_plan=[])
    with pytest.raises(TimeoutError):
        hb.receive(io, P0, POSES)
    assert "빈 통 잡기" not in io.log                             # 넛지가 없으면 안 닫음


def test_receive_key_mode():
    io = FakeIO(nudge_plan=[])
    out = hb.receive(io, dict(P0, nudge="key"), POSES)
    assert "(Enter)" in io.log and out["receive"] == "완료"


def test_receive_retries_grip():
    io = FakeIO(grips=[(0.0, False), (20.0, True), (63.0, True)], nudge_plan=[(2.0, "tap"), (6.0, "tap"), (10.0, "tap")])
    out = hb.receive(io, P0, POSES)
    assert out["tries"] == 3 and out["grip_w"] == 63.0
    assert io.opened.count(P0["open_w"]) == 3                   # 처음 + 못 잡은 두 번


def test_receive_gives_up_after_tries():
    io = FakeIO(grips=[(0.0, False)], nudge_plan=[(2.0, "tap"), (6.0, "tap"), (10.0, "tap")])
    with pytest.raises(RuntimeError, match="못 잡음"):
        hb.receive(io, P0, POSES)
    assert not io.downs                                         # 못 잡았으면 안 옮김


def test_receive_ignores_push_into_gripper():
    io = FakeIO(push_dir=TOOL_Z)                                 # 사람이 통을 안쪽으로 밀어 넣기만 함
    with pytest.raises(TimeoutError):
        hb.receive(io, P0, POSES)
    assert "빈 통 잡기" not in io.log


def test_receive_switch_pushed_does_not_close():
    io = FakeIO(switch=[True, False], nudge_plan=[(2.0, "tap"), (6.0, "tap")])
    out = hb.receive(io, P0, POSES)
    assert out["switch"] == 1 and out["tries"] == 2 and out["receive"] == "완료"
    assert io.log.count("빈 통 잡기") == 1                       # 스위치가 눌린 첫 번에는 안 닫음


# ------------------------------------------------------------
# 옵션 (handover)
# ------------------------------------------------------------
def test_handover_options_receive():
    P, flags = handover.options(["pick", "receive", "nudge=push", "nudge_n=8", "shift_x=-4", "grip_tries=2", "nudge_dir=xy",
                                 "regrip=1", "speed=50", "retry=2"])
    assert flags == {"pick", "receive"} and P["nudge"] == "push" and P["nudge_n"] == 8.0 and P["nudge_dir"] == "xy"
    assert P["shift_x"] == -4.0 and P["grip_tries"] == 2 and isinstance(P["grip_tries"], int) and P["regrip"] == 1
    assert P["speed"] == 50.0 and P["retry"] == 2 and isinstance(P["retry"], int)
    P, _ = handover.options([])
    assert P["nudge"] == "tap" and P["approach"] == 10.0 and P["nudge_dir"] == "side" and P["shift_x"] == 0.0 and P["retry"] == 3 and P["regrip"] == 0
    assert (P["seat_x"], P["seat_y"]) == (561.0, -226.0)        # 펜던트 값에서 Y 만 순응제어로 밀린 만큼 옮김 (12-17 16:51)
    assert P["hold"] == 0.4 and P["open_wait"] == 1.0             # 판단은 원래대로, 판단 뒤 1 초 더 쥐고 있다가 벌림
    assert P["grip_n"] == 25.0
    assert P["y"] - handover.DESK_REACH >= handover.DESK_Y        # 건네는 자리가 책상 안


def test_wrist_r():
    assert handover.wrist_r(268, -550, -50) == pytest.approx(413, abs=2)      # 12-16 실제 로봇에서 된 자세
    assert handover.wrist_r(268, -229, 30) == pytest.approx(337, abs=2)
    assert handover.wrist_r(268, -255, -50) == pytest.approx(169, abs=2)      # 12-17 11:37 J3 한계로 안 된 쪽
    P, _ = handover.options([])
    assert handover.wrist_r(P["x"], P["y"], P["yaw"]) >= handover.WRIST_R_MIN
    # 기본 자리로 가는 직선 (통 위 -> 건네는 자리) 내내 손목이 충분히 멂
    for t in [k / 10 for k in range(11)]:
        x, y = 567.55 + (P["x"] - 567.55) * t, -228.62 + (P["y"] + 228.62) * t
        assert handover.wrist_r(x, y, P["yaw"] * t) >= 380.0


@pytest.mark.parametrize("bad", [["x=268"], ["twist=1"], ["nudge=hand"], ["open_w=60"], ["stop_n=50"], ["recieve"], ["foo=1"],
                                 ["nudge_dir=z"], ["y=-300"], ["y=-550"], ["speed=150"], ["regrip=2"], ["put=floor"], ["in_min=40"], ["grip_n=50"], ["open_wait=9"], ["table_v=40"], ["retry=4"], ["take", "pick"], ["take", "held"], ["soft=2"], ["seat_n=40"], ["seat_x=600"], ["seat_y=-180"]])
def test_handover_options_reject(bad):
    with pytest.raises(ValueError):
        handover.options(bad)


def test_low_seat_regrips_above_arm_limit():
    """12-17 14:41 실제: 받침 높이(104.7) 그대로면 다시 잡는 TCP 91.7 -> 관절이 책상에 닿음.
    다시 잡는 높이를 FLOOR_SAFE_Z 로 올리고, 받침에 넣는 높이도 그만큼 올림"""
    seat = [564.67, -221.91, 104.7, 178.07, -90.82, -89.55]
    pp = hb.place_poses(seat, P0)
    assert pp["floor_grip"][2] == pytest.approx(hb.FLOOR_SAFE_Z) and pp["floor_down"][2] == pytest.approx(hb.FLOOR_SAFE_Z)
    assert pp["seat_z"] == pytest.approx(hb.FLOOR_SAFE_Z + hb.FLOOR) == pp["seat2_z"]         # 기본 regrip=1: 첫 번째도 다시 잡은 높이로 넣음
    assert pp["down"][2] == pytest.approx(pp["seat_z"] - hb.PRESS_MM)
    assert pp["floor_hi"][2] - pp["floor_grip"][2] == pytest.approx(hb.HOLDER_H + P0["approach"])
    for k in ("floor_start", "floor_down", "floor_grip", "floor_hi"):                 # 책상 자리에서는 FLOOR_SAFE_Z 아래로 안 감
        assert pp[k][2] >= hb.FLOOR_SAFE_Z
    pp0 = hb.place_poses(seat, dict(P0, regrip=0))                   # 다시 잡지 않으면 조금 더 아래까지 내려감 (아래를 쥐었어도 닿게)
    assert pp0["seat_z"] == pp["seat_z"] and pp0["down"][2] == pytest.approx(104.7 - hb.PRESS_MM)


def test_floor_spot_default_near_seat():
    """책상 자리 기본: 받침에서 +X 100 mm (가상 table_spot 으로 고름)"""
    assert hb.DEFAULTS["floor_x"] - hb.DEFAULTS["seat_x"] == pytest.approx(100.0, abs=5.0)
    assert abs(hb.DEFAULTS["floor_y"] - hb.DEFAULTS["seat_y"]) <= 5.0


TAPS = [(3.0 + 40.0 * k, "tap") for k in range(8)]       # 넛지를 40 초마다 (받기·돌려주기·다시 받기 ...)


def test_rehand_when_table_missed():
    """12-17 사용자: 너무 아래 쥐어 책상에 안 닿으면 사람에게 다시 건네고 (툭 밀면 놓음), 다시 받아 처음부터"""
    io = FakeIO(real=True, stops=[hb.FLOOR_SAFE_Z, TABLE + 20.0], nudge_plan=TAPS)   # 1번째 안 닿음, 2번째는 닿음
    out = hb.receive(io, P0, POSES)
    assert out["rehand"] == 1 and out["insert"] == "1번에" and out["receive"] == "완료"
    assert io.closes == 3                                          # 받기, 다시 받기, 책상에서 다시 잡기
    i = io.log.index("다시 건네려고 들기")
    assert io.log[i:i + 6] == ["다시 건네려고 들기", "관절 이동: 다시 사람 쪽으로 (받은 길 거꾸로)", "천천히 내밀기",
                               "통을 잡고 툭 밀면 놓음", "그리퍼 벌려 통 돌려주기", f"사람이 통을 빼기를 기다림 ({P0['take_s']:g} 초)"]
    assert ("joint", "back") in io.moves and ("hand_slow", POSES["hand"]) in io.moves
    assert any(n.startswith("넛지를 기다림") and "다시 받기 1번째" in n for n in io.log)
    pp = hb.place_poses(SEAT, P0)
    assert min(d[2] for d in io.downs[:2]) >= hb.FLOOR_SAFE_Z           # 몇 번을 해도 책상 자리에서 FLOOR_SAFE_Z 아래로 안 감
    assert io.downs[0] == pp["floor_down"] and io.downs[1] == pp["floor_down"]


def test_rehand_gives_up_after_limit():
    io = FakeIO(real=True, stops=[hb.FLOOR_SAFE_Z] * 5, nudge_plan=TAPS)
    out = {}
    with pytest.raises(hb.TableMiss):
        hb.receive(io, dict(P0, rehand=2), POSES, out=out)
    assert out["rehand"] == 2 and io.log.count("다시 건네려고 들기") == 2 and io.closes == 3


def test_no_rehand_after_insert_attempt():
    """넣다가 못 넣어 다시 잡을 때 (로봇이 쥔 높이) 책상에 안 닿으면 다시 건네지 않고 멈춤"""
    io = FakeIO(real=True, stops=[TABLE + 5.0, 140.0, hb.FLOOR_SAFE_Z], nudge_plan=TAPS)   # 놓기 닿음, 넣기 높이 멈춤, 다시 놓기 안 닿음
    out = {}
    with pytest.raises(hb.TableMiss):
        hb.receive(io, P0, POSES, out=out)
    assert out["rehand"] == 0 and "다시 건네려고 들기" not in io.log


def test_retry_counts_regripped_bottle_as_standing():
    """12-17 16:31 실제: 다시 잡은 높이 = 내려가는 끝(Z 100) 이라 힘을 못 느껴 멈췄음. 다시 세울 때는 거기까지 갔으면 선 것으로 봄"""
    seat = SEAT[:2] + [100.0] + SEAT[3:]                          # 실제처럼 FLOOR_SAFE_Z 로 올려 잡는 낮은 받침
    pp = hb.place_poses(seat, P0)
    assert pp["floor_grip"][2] == hb.FLOOR_SAFE_Z
    io = FakeIO(real=True, stops=[100.4, 137.5, 100.1])           # 그날 멈춘 Z 그대로. 네 번째(다시 넣기)는 끝까지
    out = hb.receive(io, dict(P0, rehand=0), dict(POSES, seat=seat))
    assert out["insert"] == "다시 잡아 2번째" and io.closes == 3


def test_only_seating_is_compliant():
    """12-17 사용자: 받침에 넣을 때만 순응제어. 책상에 세울 때는 아님. 다시 넣을 때도 같음"""
    io = FakeIO(stops=[TABLE, RIM, TABLE])
    hb.receive(io, P0, POSES)
    assert io.softs == [(False, P0["stop_n"]), (True, P0["seat_n"])] * 2
    io = FakeIO(stops=[TABLE])
    hb.receive(io, dict(P0, soft=0), POSES)
    assert [s for s, _ in io.softs] == [False, False]


class SoftRobot:
    """make_io 의 순응제어 순서를 보는 흉내 로봇. 목표 Z 137 에 걸림"""
    DR_BASE = 0

    def __init__(self, drift=0.0, fail=False):
        self.calls, self.p, self.n, self.drift, self.fail = [], [564.67, -221.91, 153.0, 0, 0, 0], 0, drift, fail
        self.crash, self.state = None, 1                  # crash: 다음 내려가기가 이 Z 에서 충돌로 멈춤

    def get_robot_state(self):
        return self.state

    def get_current_posx(self, ref):
        return list(self.p), 0

    def task_compliance_ctrl(self, stx, t):
        self.calls.append("soft")
        self.p[0] += self.drift
        return 0

    def release_compliance_ctrl(self):
        self.calls.append("release")
        return 0

    def amovel(self, pose, **kw):
        self.calls.append("down")
        self.n, self.p[2] = 12, 137.0
        if self.crash:
            self.n, self.p[2], self.crash, self.state = 3, self.crash, None, 5
        return -1 if self.fail else 0

    def check_motion(self):
        self.n = max(0, self.n - 1)
        return 2 if self.n else 0


def soft_io(monkeypatch, robot, line=None):
    pytest.importorskip("DR_common2")
    pytest.importorskip("dsr_msgs2.srv")
    import sys
    from types import SimpleNamespace
    import rclpy
    from labper.pour_move import Gripper
    monkeypatch.setattr(handover.time, "sleep", lambda s: None)
    monkeypatch.setattr(rclpy, "spin_until_future_complete", lambda *a, **k: None)
    stop = SimpleNamespace(wait_for_service=lambda timeout_sec: True, srv_name="x",
                           call_async=lambda r: robot.calls.append("halt"))
    node = SimpleNamespace(create_client=lambda *a: stop)
    rg = SimpleNamespace(status=lambda: Gripper.GRIPPED)
    return handover.make_io(node, robot, True, rg, None, line, None, None, lambda: [0.0, 0.0, 0.0], P0, {}, {})


def test_compliance_is_always_released(monkeypatch):
    pose = [564.67, -221.91, 111.0, 90.0, 90.0, 90.0]
    r = SoftRobot()
    z, hit = soft_io(monkeypatch, r).descend(pose, 15.0, soft=True)
    assert z == 137.0 and r.calls == ["soft", "down", "halt", "release"]
    r = SoftRobot(fail=True)                                       # 내려가기 오류여도 끔
    with pytest.raises(RuntimeError, match="내려가는"):
        soft_io(monkeypatch, r).descend(pose, 15.0, soft=True)
    assert r.calls[-2:] == ["halt", "release"]
    r = SoftRobot(drift=8.0)                                       # 켜자마자 밀리면 안 내려감
    with pytest.raises(RuntimeError, match="밀림"):
        soft_io(monkeypatch, r).descend(pose, 15.0, soft=True)
    assert "down" not in r.calls and r.calls[-1] == "release"
    r = SoftRobot()
    soft_io(monkeypatch, r).descend(pose, 8.0, 15.0)               # 책상에 세울 때는 순응제어를 안 켬
    assert "soft" not in r.calls


def crash_io(monkeypatch, r, z):
    """한 번 충돌로 멈추는 로봇. 복구(recover)는 사람이 확인한 것으로 치고 순서만 적음"""
    from labper import collision
    io = soft_io(monkeypatch, r, line=lambda p, v: (r.calls.append(("line", p[2])), r.p.__setitem__(2, p[2])))
    r.crash = z

    def recover(*a):
        r.calls.append("recover")
        r.state = 1
    monkeypatch.setattr(collision, "recover", recover)
    return io


def test_crash_while_seating_is_not_pressed_again(monkeypatch):
    """12-20: 받침에 넣다 충돌로 멈추면 걸린 것으로 봄. 멈춘 동안은 명령을 안 보내고, 복구한 뒤 순응제어를 끔. 더 누르지 않음"""
    r = SoftRobot()
    io = crash_io(monkeypatch, r, 145.0)
    assert io.descend([564.67, -221.91, 111.0, 90.0, 90.0, 90.0], 15.0, soft=True) == (145.0, True)
    assert r.calls == ["soft", "down", "recover", "release"] and io.side is None


def test_crash_in_the_air_is_not_taken_as_table(monkeypatch):
    """12-20: 책상으로 내려가다 충돌로 멈추면 (공중일 수 있음) 닿았다고 안 보고, 출발 높이로 올라가 다시 내려감"""
    r = SoftRobot()
    io = crash_io(monkeypatch, r, 145.0)
    assert io.descend([564.67, -221.91, 111.0, 90.0, 90.0, 90.0], 8.0, 15.0) == (137.0, False)
    assert r.calls == ["down", "recover", ("line", 153.0), "down"]


def test_take_option():
    """12-17 사용자: 빈 통 받고 꽂는 부분만 시험"""
    P, flags = handover.options(["take", "speed=50"])
    assert flags == {"take"} and P["speed"] == 50


def test_retry_moves_to_where_compliance_was_pushed():
    """12-17 16:51 실제: 12 mm 들어가 걸리고 X -2.2, Y -2.8 mm 밀림 -> 다시 넣을 때 그만큼 옮긴 자리로"""
    pp = hb.place_poses(SEAT, P0)
    io = FakeIO(stops=[TABLE, RIM - 12.0, TABLE])
    io.side = (-2.2, -2.8)
    out = hb.receive(io, P0, POSES)
    assert out["insert"] == "다시 잡아 2번째"
    assert io.downs[3][:2] == pytest.approx([SEAT[0] - 2.2, SEAT[1] - 2.8]) and io.downs[3][2] == pp["down2"][2]
    up = [p for k, p in io.moves if k == "open_slow"][-1]             # 놓고는 꽂힌 자리에서 똑바로 위로
    assert up[:2] == pytest.approx([SEAT[0] - 4.4, SEAT[1] - 5.6])
    io = FakeIO(stops=[TABLE, RIM, TABLE])                            # 입구에 얹혀만 있었으면 밀린 값을 안 믿음
    io.side = (-2.2, -2.8)
    hb.receive(io, P0, POSES)
    assert io.downs[3] == pp["down2"]


def test_learned_shift_is_limited():
    assert hb.learn([-6.0, 0.0], (-5.0, 9.0)) == [hb.OFF_X[0], hb.OFF_Y[1]]


def test_switch_pushed_on_table_backs_off_before_closing():
    """12-17 16:51 실제: 스위치가 눌린 채 닫으려다 멈춤 -> 뒤로 빼고 잡고, 꽂는 자리도 그만큼 옮김"""
    pp = hb.place_poses(SEAT, P0)
    io = FakeIO(stops=[TABLE], switch=[False, True, False])           # 받을 때 괜찮고, 책상에서 눌림, 빼면 떨어짐
    hb.receive(io, P0, POSES)
    g = pp["floor_grip"]
    assert ("open_slow", hb.with_z(g, g[2], dx=-hb.BACK_OFF)) in io.moves
    assert io.downs[1][0] == pytest.approx(pp["down"][0] - hb.BACK_OFF)
    io = FakeIO(stops=[TABLE], switch=[False, True, True])            # 빼도 눌려 있으면 닫지 않음
    with pytest.raises(RuntimeError, match="닫지 않고"):
        hb.receive(io, P0, POSES)
    assert io.closes == 1


# ------------------------------------------------------------
# 고정 자리의 빈 통 집어 넣기 (fetch, 12-17 저녁 사용자: full_process 는 사람에게서 안 받음)
# ------------------------------------------------------------
def test_fetch_poses_user_values():
    fp = hb.fetch_poses(PT)
    assert fp["pick"] == [696.0, -241.8, 123.0, 179.0, -89.0, -88.0]          # 사용자가 준 잡는 자리·자세
    assert fp["seat_z"] == pytest.approx(123.0 - 20.0 + hb.FLOOR)              # 2 cm 받침 위에서 쥔 높이 그대로 구멍 바닥(13 mm)에 앉음 = 116
    assert fp["start"][2] == pytest.approx(fp["seat_z"] + hb.HOLE_DEPTH + PT["approach"])
    assert fp["down"][2] < fp["seat_z"] and fp["start"][:2] == [PT["in_x"], PT["in_y"]]
    assert all(p[3:] == hb.PICK_ROT for k, p in fp.items() if isinstance(p, list))   # 자세를 안 돌리고 옮김
    # 들고 옮길 때 통 바닥이 받침 윗면(43)보다 위
    bottom = fp["pick_up"][2] - fp["hang"]
    assert bottom > hb.TABLE_TCP + hb.HOLDER_H + 20.0 and fp["seat_up"][2] == fp["pick_up"][2]


def test_fetch_order_and_insert_first_time():
    fp = dict(hb.fetch_poses(PT), end=[567.55, -228.62, 520.0] + hb.PICK_ROT)
    io = FakeIO(real=True)
    out = hb.fetch(io, PT, fp)
    assert out["insert"] == "1번에" and out["receive"] == "고정 자리에서 집어 넣음"
    assert io.moves[:6] == [("joint", "pick"), ("open_free", fp["pick_near"]), ("open_near", fp["pick"]),
                            ("lift", fp["pick_up"]), ("carry", fp["seat_up"]), ("near", fp["start"])]
    assert io.downs == [fp["down"]] and io.softs[0][0] is True                  # 순응제어로 넣음
    assert io.opened == [hb.OPEN_W, out["grip_w"] + 10.0] and io.closes == 1
    assert io.moves[-1] == ("open_free", fp["end"])
    # 웹: 이름에 '빈 통·넛지·손을 떼·거둬들이' 가 있으면 "빈 통을 건네 주세요" 창이 뜸 -> 없어야 함. 첫 단계에 '받침'
    assert not any(w in name for name in io.log for w in ("빈 통", "넛지", "손가락 사이", "손을 떼", "거둬들이"))
    assert "받침" in io.log[0]


def test_fetch_retries_then_gives_up_holding():
    fp = hb.fetch_poses(PT)
    io = FakeIO(real=True, stops=[fp["start"][2]] * 10)                      # 매번 입구에서 걸림
    with pytest.raises(RuntimeError, match="받침에 넣지 못함"):
        hb.fetch(io, PT, fp)
    assert len(io.downs) == PT["retry"] + 1 and len(io.opened) == 1           # 그리퍼는 벌리지 않음 (통을 쥔 채)


def test_fetch_grip_miss_opens_and_stops():
    io = FakeIO(real=True, grips=[(0.0, False)])
    with pytest.raises(RuntimeError, match="잡지 못함"):
        hb.fetch(io, PT, hb.fetch_poses(PT))
    assert io.opened == [hb.OPEN_W, hb.OPEN_W] and not io.downs


def test_fetch_options_checked():
    with pytest.raises(ValueError):
        hb.check_options(dict(PT, pick_z=50.0))                              # 관절이 책상에 닿는 높이 아래
    handover.options(["pick_z=125", "stand=20"])
    with pytest.raises(ValueError):
        handover.options(["receive", "fetch"])


def test_full_process_uses_fetch_not_receive():
    ft = pytest.importorskip("labper.full_process")
    import inspect
    src = inspect.getsource(ft)
    assert "fetch=fetch" in src and "receive=" not in src and "nofetch" in ft.WORDS
