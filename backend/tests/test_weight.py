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
