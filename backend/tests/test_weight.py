import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "app"))
import weight as w
from run_listener import RunRecorder


def force(fz):
    return [0, 0, fz, 0, 0, 0]


def test_estimator_reads_last_force_of_each_phase():
    e = w.WeightEstimator()
    assert e.feed("unit_5 A 자리로 들어가기 (+X), 빈손 힘 재기", force(0.5)) is None
    assert e.feed("unit_5 A 자리로 들어가기 (+X), 빈손 힘 재기", force(0.2)) is None
    assert e.feed("unit_6 A 잡기") is None
    assert e.feed("unit_7 그 자리에서 240 mm 들기, 무게 재기", force(-3.0)) is None
    assert e.feed("unit_7 그 자리에서 240 mm 들기, 무게 재기", force(-6.0)) is None
    r = e.feed("unit_8 붓기 위치 위로 가기", force(1.0))
    assert r["bottle"] == "A" and abs(r["z_g"] - 6.2 / 9.80665 * 1000) < 0.1
    assert r["weight_g"] == round((r["z_g"] - 174) / 1.126) and r["liquid_g"] == r["weight_g"] - 80
    assert e.feed("unit_9 다음") is None                      # 한 번만 낸다


def test_estimate_limits_and_file(tmp_path):
    assert w.estimate(100) is None                             # 오프셋보다 작으면 병이 없는 것
    assert w.estimate(174 + 1.126 * 400)["in_range"] and not w.estimate(174 + 1.126 * 700)["in_range"]
    assert w.estimate(600, "B")["verified_position"] is False
    p = str(tmp_path / "w.json")
    assert w.read_weight(p) is None
    w.write_weight(w.estimate(624), p, now=1000.0)
    assert w.read_weight(p, now=1001.0)["weight_g"] == 400 and w.read_weight(p, now=1000.0 + 13 * 3600) is None


def test_recorder_calls_on_weight(tmp_path):
    got = []
    rec = RunRecorder(str(tmp_path), hz=10, on_weight=got.append)
    def step(t, phase, fz=None):
        rec.on_message({"run": "r1", "event": "alive", "name": "pour_unit", "phase": phase}, now=t)
        if fz is not None:
            rec.on_extra("force", force(fz))
        rec.on_joint([0] * 6)
        rec.tick(now=t)
    step(1.0, "unit_5 A 자리로 들어가기 (+X), 빈손 힘 재기", 0.2)
    step(2.0, "unit_7 그 자리에서 240 mm 들기, 무게 재기", -6.0)
    step(3.0, "unit_8 붓기 위치 위로 가기")
    assert len(got) == 1 and got[0]["weight_g"] == w.estimate(6.2 / 9.80665 * 1000)["weight_g"]


def test_recorder_weighs_only_pour_unit(tmp_path):
    got = []
    rec = RunRecorder(str(tmp_path), hz=10, on_weight=got.append)
    for t, phase, fz in [(1.0, "probe_5 A 자리로 들어가기 (+X), 빈손 힘 재기", 0.2),
                         (2.0, "probe_7 그 자리에서 240 mm 들기, 무게 재기", -6.0), (3.0, "probe_8 붓기 위치 위로 가기", None)]:
        rec.on_message({"run": "p1", "event": "alive", "name": "tilt_probe", "phase": phase}, now=t)
        if fz is not None:
            rec.on_extra("force", force(fz))
        rec.on_joint([0] * 6)
        rec.tick(now=t)
    rec.on_message({"run": "p1", "event": "end", "name": "tilt_probe", "result": "완료"}, now=4.0)
    assert got == []


# 2026-12-12 16:24 실행의 실제 값 (저울 500 g): Z 739.4 g, J4~J6 토크 차이 [-0.153, -0.484, 0.024] Nm
DJT = [0.0, 0.0, 0.0, -0.153, -0.484, 0.024]


def test_estimate_uses_wrist_torque_at_a():
    r = w.estimate(739.4, "A", DJT)
    assert r["method"] == "z+jt" and abs(r["weight_g"] - 500) <= 6 and r["error_g"] == 10
    assert r["weight_z_g"] == round((739.4 - 174) / 1.126) and r["liquid_g"] == r["weight_g"] - 80


def test_estimate_falls_back_to_z_without_torque_or_at_b():
    for r in (w.estimate(739.4), w.estimate(739.4, "B", DJT)):      # 토크 식은 A 자리 자세에서만 맞췄다
        assert r["method"] == "z" and r["weight_g"] == r["weight_z_g"] and r["error_g"] == 15
    assert w.estimate(100, "A", DJT) is None                        # 병이 없으면 토크가 있어도 내지 않는다


def test_recorder_passes_torque_read_on_separate_rows(tmp_path):
    got = []
    rec = RunRecorder(str(tmp_path), hz=10, on_weight=got.append)
    def step(t, phase, kind=None, values=None):
        rec.on_message({"run": "r1", "event": "alive", "name": "pour_unit", "phase": phase}, now=t)
        if kind:
            rec.on_extra(kind, values)
        rec.on_joint([0] * 6)
        rec.tick(now=t)
    zero, lift = "unit_5 A 자리로 들어가기 (+X), 빈손 힘 재기", "unit_7 그 자리에서 240 mm 들기, 무게 재기"
    step(1.0, zero, "force", force(0.0))
    step(2.0, zero, "jt", [0, 0, 0, 0.9, -2.2, -0.1])
    step(3.0, lift, "force", force(-739.4 * 9.80665 / 1000))
    step(4.0, lift, "jt", [0, 0, 0, 0.9 - 0.153, -2.2 - 0.484, -0.1 + 0.024])
    step(5.0, "unit_8 붓기 위치 위로 가기")
    assert len(got) == 1 and got[0]["method"] == "z+jt" and abs(got[0]["weight_g"] - 500) <= 6


def pour(rec, name, phases_forces, run="r9"):
    for i, (phase, fz) in enumerate(phases_forces, 1):
        rec.on_message({"run": run, "event": "alive", "name": name, "phase": phase}, now=float(i))
        if fz is not None:
            rec.on_extra("force", force(fz))
        rec.on_joint([0] * 6)
        rec.tick(now=float(i))


def test_recorder_weighs_full_process_and_names_the_run(tmp_path):
    for name in ("full_process", "full_process2"):
        got = []
        rec = RunRecorder(str(tmp_path), hz=10, on_weight=got.append)
        pour(rec, name, [("A 자리로 들어가기 (+X), 빈손 힘 재기", 0.2), ("그 자리에서 240 mm 들기, 무게 재기", -6.0), ("붓기 위치 위로 가기", None)])
        assert len(got) == 1 and got[0]["run"] == "r9" and got[0]["name"] == name


def test_history_appends_one_line_per_estimate(tmp_path):
    p = str(tmp_path / "h.jsonl")
    w.append_history(dict(w.estimate(739.4, "A", DJT), run="r1", name="pour_unit"), p, now=100.0)
    w.append_history(w.estimate(624), p, now=200.0)
    rows = [json.loads(l) for l in open(p, encoding="utf-8")]
    assert [r["at"] for r in rows] == [100.0, 200.0] and rows[0]["run"] == "r1" and rows[0]["method"] == "z+jt"
    assert rows[0]["djt"] == DJT and rows[1]["djt"] is None          # 나중에 식을 다시 맞출 수 있게 입력값도 남긴다
    w.append_history(w.estimate(624), str(tmp_path), now=1.0)       # 쓸 수 없어도 예외를 내지 않는다


def test_same_pose_zero_uses_the_robot_program_formula():
    """빈손을 병 드는 자세에서 잰 실행(pour_target)은 pour_move 와 같은 식: A (Z-174)/1.126, B Z 그대로."""
    for bottle, z_g, expected in (("A", 737.0, 500), ("B", 495.0, 495)):
        e = w.WeightEstimator()
        e.feed(f"3 {bottle} 자리 위 240 mm (병을 들 자세) 로 관절 이동, 빈손 힘 재기", force=[0, 0, 0.0], jt=[0] * 6)
        e.feed("5 그 자리에서 240 mm 들기, 무게 재기", force=[0, 0, -z_g * 9.80665 / 1000], jt=[0, 0, 0, 1, 1, 1])
        r = e.feed("6 다음")
        assert r["weight_g"] == expected and r["method"] == "same_pose" and r["bottle"] == bottle


def test_read_bottles_gives_the_latest_of_each(tmp_path):
    p = str(tmp_path / "h.jsonl")
    assert w.read_bottles(p) == {}
    for bottle, g, at in (("A", 500, 100.0), ("B", 400, 200.0), ("A", 450, 300.0)):
        w.append_history({"bottle": bottle, "weight_g": g}, path=p, now=at)
    with open(p, "a") as f:
        f.write("깨진 줄\n")
    got = w.read_bottles(p, now=400.0)
    assert got["A"]["weight_g"] == 450 and got["B"]["weight_g"] == 400
    assert w.read_bottles(p, now=250.0 + 12 * 3600).keys() == {"A"}


def test_mixing_jar_is_weighed_during_shake():
    """섞기에서 통을 들 때 잰 값: 결과 통 무게. 단계 이름은 shake_move.py 가 내는 것."""
    import pathlib
    src = (pathlib.Path(__file__).parents[2] / "labper/src/labper/labper/shake_move.py").read_text(encoding="utf-8")
    assert "통 들 자세), 빈손 힘 재기" in src and "들기, 무게 재기" in src
    e = w.WeightEstimator()
    e.bottle = "B"                                          # 앞에서 B 병을 잰 뒤
    e.feed("shake_5 똑바로 통 위 240 mm 까지 내려가기 (통 들 자세), 빈손 힘 재기", force=[0, 0, -1.0])
    e.feed("shake_8 똑바로 240 mm 들기, 무게 재기", force=[0, 0, -1.0 - 420 * 9.80665 / 1000])
    r = e.feed("shake_9 다음")
    assert r["bottle"] == "통" and r["weight_g"] == 420 and r["method"] == "same_pose"


def test_a_zero_from_below_uses_raw_z():
    """단계 이름에 '아래에서 올라와' 가 있으면 A 도 보정식 없이 Z 그대로. (지금 pour_move 는 A 를 J2+J3 토크로 재고 이 이름을 내지 않는다 - 12-15 합친 뒤)"""
    e = w.WeightEstimator()
    e.feed("3 A 자리 위 240 mm (병을 들 자세) 로 관절 이동, 아래에서 올라와 빈손 힘 재기", force=[0, 0, 0.0], jt=[0] * 6)
    e.feed("5 그 자리에서 240 mm 들기, 무게 재기", force=[0, 0, -500 * 9.80665 / 1000], jt=[0, 0, 0, 1, 1, 1])
    r = e.feed("6 다음")
    assert r["weight_g"] == 500 and r["method"] == "same_pose"


def test_a_same_pose_uses_j2_j3_torque():
    """pour_move 와 같은 식: A 무게(g) = -(J2+J3 토크 변화 mNm) / 13.39. 토크를 못 읽으면 보정식."""
    djt = [0, -3.0, -3.0, 0, 0, 0]                         # Nm. 합 -6 Nm = -6000 mNm -> 448 g
    r = w.estimate(500.0, "A", djt, same_pose=True)
    assert r["method"] == "j23" and r["weight_g"] == 448
    assert w.estimate(500.0, "B", djt, same_pose=True)["method"] == "same_pose"       # B 는 Z 그대로
    assert w.estimate(500.0, "A", None, same_pose=True)["method"] == "same_pose"      # 토크가 없으면 Z 로 돌아감
    assert w.estimate(500.0, "A", [0, 5, 5, 0, 0, 0], same_pose=True)["method"] == "same_pose"   # 음수 무게면 안 씀


def test_cup_estimate_from_row_and_file(tmp_path):
    """컵 붓기 한 줄 -> 저울 값 없이 로봇 누적 + 빈 병 80 g"""
    row = {"실행ID": "R1", "단계": "2", "로봇 누적(g)": "34.88", "저울 총(g)": ""}
    est = w.cup_estimate_from_row(row)
    assert est == {"run": "R1", "n": 2, "weight_g": 115, "poured_g": 35}
    assert w.cup_estimate_from_row({"실행ID": "R1"}) is None
    p = str(tmp_path / "cup.json")
    assert w.read_cup_estimate(p) is None
    w.write_cup_estimate(est, p, now=1000.0)
    assert w.read_cup_estimate(p, now=1001.0)["weight_g"] == 115
    assert w.read_cup_estimate(p, now=1000.0 + 13 * 3600) is None


def test_record_listener_writes_cup_estimate(tmp_path, monkeypatch):
    import record_listener as rl
    monkeypatch.setattr(w, "CUP_PATH", str(tmp_path / "cup.json"))
    rl.RecordListener.handle({"kind": "csv", "name": "cup_pour6.csv", "row": {"실행ID": "R", "단계": "1", "로봇 누적(g)": "20"}})
    rl.RecordListener.handle({"kind": "csv", "name": "full_runs.csv", "row": {"로봇 누적(g)": "999"}})     # 다른 파일은 무시
    assert w.read_cup_estimate(str(tmp_path / "cup.json"))["weight_g"] == 100


def test_record_listener_takes_robot_bottle_weight(tmp_path, monkeypatch):
    """로봇이 계산해 보낸 받는 병 무게(cup_bottle)는 다시 계산하지 않고 그대로 쓴다"""
    import record_listener as rl
    monkeypatch.setattr(w, "CUP_PATH", str(tmp_path / "cup.json"))
    rl.RecordListener.handle({"kind": "row", "name": "cup_bottle", "row": {"실행ID": "R", "단계": 2, "받는 병(g)": 226, "부은 양(g)": 146}})
    est = w.read_cup_estimate(str(tmp_path / "cup.json"))
    assert (est["weight_g"], est["poured_g"], est["n"]) == (226, 146, 2)
    rl.RecordListener.handle({"kind": "row", "name": "cup_bottle", "row": {"실행ID": "R"}})      # 칸이 없으면 무시 (값 안 바뀜)
    assert w.read_cup_estimate(str(tmp_path / "cup.json"))["weight_g"] == 226
