"""runs_store 시험 (MinIO 없이). 실행: cd hmi && python3 -m pytest test_runs_store.py"""
import math
import json
import subprocess

import runs_store as rs

LS = "\n".join(json.dumps(o) for o in [
    {"status": "success", "type": "file", "size": 120, "key": "runs/20261211/20261211_203000_slot_move_완료.jsonl", "lastModified": "x"},
    {"status": "success", "type": "file", "size": 10, "key": "runs/20261210/20261210_101500_lid_open_오류.jsonl"},
    {"status": "success", "type": "folder", "key": "runs/20261211/"},
    {"status": "success", "type": "file", "size": 5, "key": "runs/x.txt"},
]) + "\nnot json\n"


def test_parse_ls_newest_first_and_filters():
    runs = rs.parse_ls(LS)
    assert [r["day"] for r in runs] == ["20261211", "20261210"]
    assert runs[0]["result"] == "완료" and runs[1]["result"] == "오류"
    assert runs[0]["key"].startswith("runs/")


def test_parse_rows_skips_bad_lines():
    text = '{"t": 1.0, "joints": [0,0,0,0,0,0], "phase": "pick"}\nbad\n{"t": 2, "joints": [1]}\n{"t": 3.5, "joints": [0,0,0,0,0,1.5708]}\n'
    rows = rs.parse_rows(text)
    assert len(rows) == 2 and rows[0]["phase"] == "pick" and rows[1]["phase"] == ""


def test_summarize():
    rows = rs.parse_rows('{"t": 1, "joints": [0,0,0,0,0,0], "phase": "a"}\n{"t": 4, "joints": [3.14159265,0,0,0,0,0], "phase": "b"}\n')
    s = rs.summarize(rows)
    assert s["seconds"] == 3 and s["phases"] == ["a", "b"] and round(s["max"][0]) == 180
    assert rs.summarize([])["rows"] == 0


def test_config_missing_and_present(tmp_path):
    assert rs.load_config({}, str(tmp_path / "none")) is None
    env = {k: "v" for k in rs.KEYS}
    assert rs.load_config(env, str(tmp_path / "none"))["bucket"] == "v"


def test_secret_not_in_error_and_not_in_args(monkeypatch):
    cfg = {"endpoint": "http://127.0.0.1:9100", "bucket": "b", "access": "AK", "secret": "TOPSECRET"}
    seen = {}

    def runner(cmd, env, **kw):
        seen["cmd"], seen["env"] = cmd, env
        return subprocess.CompletedProcess(cmd, 1, "", "TOPSECRET leaked")
    monkeypatch.setattr(rs.os.path, "exists", lambda p: True)
    store = rs.RunStore(cfg, runner)
    try:
        store.list_runs()
        assert False
    except rs.RunStoreError as e:
        assert "TOPSECRET" not in str(e)
    assert all("TOPSECRET" not in a for a in seen["cmd"])
    assert "TOPSECRET" in seen["env"]["MC_HOST_rd2"]


def test_parse_ls_hides_test_runs():
    text = "\n".join([
        '{"status":"success","type":"file","size":1,"key":"runs/99990101/99990101_000000_테스트_완료.jsonl"}',
        '{"status":"success","type":"file","size":1,"key":"runs/20261211/20261211_212938_67915_sig_test_완료.jsonl"}',
        '{"status":"success","type":"file","size":1,"key":"runs/20261212/20261212_101500_slot_move_완료.jsonl"}'])
    assert [r["name"] for r in rs.parse_ls(text)] == ["20261212_101500_slot_move_완료.jsonl"]


def test_phase_segments():
    rows = [{"t": 10.0, "joints": [0] * 6, "phase": ""},
            {"t": 11.0, "joints": [0] * 6, "phase": "1/3 위로 이동"},
            {"t": 12.0, "joints": [0] * 6, "phase": "1/3 위로 이동"},
            {"t": 14.0, "joints": [0] * 6, "phase": "2/3 내려가기"},
            {"t": 15.0, "joints": [0] * 6, "phase": "2/3 내려가기"}]
    segs = rs.phase_segments(rows)
    assert [(g["num"], g["total"], g["text"]) for g in segs] == [(1, 3, "위로 이동"), (2, 3, "내려가기")]
    assert (segs[0]["t0"], segs[0]["t1"], segs[1]["t0"], segs[1]["t1"]) == (1.0, 4.0, 4.0, 5.0)
    assert rs.phase_segments([]) == []


def test_pour_store(tmp_path):
    import sqlite3
    import pour_store as ps
    assert ps.run_id_of("20261212_122150_186489_pour_move_완료") == "20261212_122150"
    assert ps.run_id_of("엉뚱한이름") is None
    db = tmp_path / "pour.db"
    c = sqlite3.connect(db)
    c.execute("create table pour_runs (run_id text primary key, a_before_g real, a_after_g real, a_poured_g real,"
              " b_before_g real, b_after_g real, b_poured_g real, recv_before_g real, recv_after_g real, recv_gain_g real)")
    c.execute("insert into pour_runs values ('r1', 520, 400, null, 520, null, null, 100, 250, null)")
    c.commit(); c.close()
    rows = ps.load_runs(str(db))
    assert ps.results(rows["r1"]) == {"a": 120.0, "b": None, "recv": 150.0}   # 계산 가능한 것만 채운다
    assert ps.load_runs(str(tmp_path / "없음.db")) == {}


def test_parse_ls_hides_aborted_pour_and_key_move():
    text = "\n".join([
        '{"type":"file","size":1,"key":"runs/20261212/20261212_100000_1_pour_move_중단.jsonl"}',
        '{"type":"file","size":1,"key":"runs/20261212/20261212_100100_2_pour_move_완료.jsonl"}',
        '{"type":"file","size":1,"key":"runs/20261212/20261212_100200_3_lid_open_중단.jsonl"}',
        '{"type":"file","size":1,"key":"runs/20261212/20261212_100300_4_key_move_오류.jsonl"}'])
    assert sorted(r["name"] for r in rs.parse_ls(text)) == ["20261212_100100_2_pour_move_완료.jsonl", "20261212_100200_3_lid_open_중단.jsonl"]


def test_run_tracker():
    import json as _j
    import run_tracker as rt
    t = rt.RunTracker(timeout_s=10)
    def msg(ev, **k): return _j.dumps({"run": "a", "event": ev, "name": "pour_move", **k})
    t.on_message(msg("start", phase=""), now=0.0, wall=1000.0)
    t.on_message(msg("alive", phase="9/17 붓기 기울이기"), now=2.0)
    s = t.snapshot(now=5.0)["cur"]
    assert (s["label"], s["num"], s["total"], s["text"], round(s["elapsed"])) == ("붓기", 9, 17, "붓기 기울이기", 5)
    t.on_message(msg("alive"), now=6.0)                              # 단계가 안 실려 와도 앞 단계를 유지
    assert t.snapshot(now=6.5)["cur"]["num"] == 9
    t.on_message(msg("end", result="완료"), now=7.0, wall=1100.0)
    s = t.snapshot(now=7.1)
    assert s["cur"] is None and s["last"]["result"] == "완료" and s["last"]["name"] == "pour_move"
    t.on_message(_j.dumps({"run": "b", "event": "start", "name": "lid_open"}), now=20.0, wall=1200.0)
    assert t.snapshot(now=40.0)["cur"] is None and t.snapshot(now=40.0)["last"]["result"] == "끊김"   # 신호가 끊기면 닫는다
    t.on_message("깨진 글", now=50.0)                                 # 깨진 신호는 무시
    assert rt.split_phase("그냥 글") == (None, None, "그냥 글")


def test_run_tracker_ignores_idle_key_move():
    import json as _j
    import run_tracker as rt
    t = rt.RunTracker(timeout_s=10)
    def msg(rid, name, phase): return _j.dumps({"run": rid, "event": "alive", "name": name, "phase": phase})
    t.on_message(msg("k", "key_move", ""), now=0.0)                  # 켜 둔 키 이동이 계속 신호를 냄
    t.on_message(msg("p", "pour_unit", "unit_3 뭔가"), now=1.0)
    for i in range(2, 8):                                            # 번갈아 와도 붓기가 계속 보이고 서로 끊지 않는다
        t.on_message(msg("k", "key_move", ""), now=float(i))
        t.on_message(msg("p", "pour_unit", "unit_3 뭔가"), now=i + 0.5)
        assert t.snapshot(now=i + 0.6)["cur"]["name"] == "pour_unit"
    assert t.snapshot(now=8)["last"] is None
    t.on_message(_j.dumps({"run": "p", "event": "end", "name": "pour_unit", "result": "완료"}), now=9.0, wall=5.0)
    s = t.snapshot(now=9.5)
    assert s["cur"]["name"] == "key_move" and s["last"]["name"] == "pour_unit"


def test_profile_and_remaining():
    segs = [[{"num": 1, "total": 3, "numbered": True, "t0": 0, "t1": 10}, {"num": 2, "total": 3, "numbered": True, "t0": 10, "t1": 30}, {"num": 3, "total": 3, "numbered": True, "t0": 30, "t1": 40}],
            [{"num": 1, "total": 3, "numbered": True, "t0": 0, "t1": 20}, {"num": 2, "total": 3, "numbered": True, "t0": 20, "t1": 40}, {"num": 3, "total": 3, "numbered": True, "t0": 40, "t1": 60}]]
    prof = rs.average_profile(segs)
    assert prof == {1: 15.0, 2: 20.0, 3: 15.0}
    assert rs.remaining_seconds(prof, 2, 5.0) == 15.0 + 15.0      # 지금 단계 15초 + 다음 단계 15초
    assert rs.remaining_seconds(prof, 2, 99.0) == 15.0            # 이미 평균보다 오래 걸렸으면 지금 단계는 0
    assert rs.remaining_seconds({}, 2, 0) is None and rs.remaining_seconds(prof, 9, 0) is None


def test_phase_without_total():
    import run_tracker as rt
    assert rt.split_phase("9 붓기: 기울이기") == (9, 0, "붓기: 기울이기")
    rows = [{"t": 0.0, "joints": [0] * 6, "phase": "1 가기"}, {"t": 2.0, "joints": [0] * 6, "phase": "2 붓기"}, {"t": 5.0, "joints": [0] * 6, "phase": "2 붓기"}]
    segs = rs.phase_segments(rows)
    assert [(g["num"], g["total"], g["numbered"]) for g in segs] == [(1, 0, True), (2, 0, True)]
    assert rs.average_profile([segs]) == {1: 2.0, 2: 3.0}


def test_resample_and_program_key():
    rows = [{"t": 10.0, "joints": [0] * 6, "phase": "", "tcp": [1.0] * 6}, {"t": 10.6, "joints": [0] * 6, "phase": ""},
            {"t": 11.2, "joints": [0] * 6, "phase": "", "tcp": [3.0] * 6}]
    out = rs.resample(rows, lambda r: r["tcp"][0] if "tcp" in r else None, 0.5)
    assert out == [(0.0, 1.0), (0.5, 1.0), (1.0, 1.0)]          # 끝(1.2초)까지, 3.0 은 1.2초에 나오므로 아직 안 들어옴
    assert rs.resample([], lambda r: 1) == []
    run = {"stem": "20261212_131211_196758_pour_move_완료", "result": "완료"}
    assert rs.program_key(run) == "pour_move"
    assert rs.program_key({"stem": "20261212_131211_lid_open", "result": "진행 중/미완료"}) == "lid_open"
    items = rs.trend_items([dict(run, key="a"), dict(run, key="b")], {"a": rows}, "pour_move")
    assert [i["seconds"] is None for i in items] == [True, False]   # 오래된 것(b)이 앞


def _mk(durs, fm):
    rows, t = [], 0.0
    for n, (d, f) in enumerate(zip(durs, fm), start=1):
        for k in range(int(d) + 1):
            row = {"t": t, "joints": [0.0, 0.1 * k, 0, 0, 0, 0], "phase": f"{n} 단계{n}", "vel": [0.0, 0.5, 0, 0, 0, 0]}
            if k == 0:
                row["force"] = [f, 0.0, 0.0, 0, 0, 0]
            rows.append(row); t += 1.0
    return rows


def test_phase_stats_baseline_flags():
    runs = [_mk([5, 5], [2.0, 2.0]) for _ in range(3)]
    items = [(rs.phase_segments(r), None) for r in runs]
    items = [(sg, rs.phase_stats(r, sg)) for (sg, _), r in zip(items, runs)]
    st = items[0][1]
    assert abs(st[0]["fmax"] - 2.0) < 1e-9 and abs(st[0]["vmax"] - math.degrees(0.5)) < 1e-6 and st[0]["travel"] > 0
    base = rs.phase_baseline(items)
    assert base[1]["n"] == 3 and base[1]["dur"] == (6.0, 0.0)
    odd = _mk([5, 12], [2.0, 9.0])                         # 2단계가 오래 걸리고 힘도 큼
    sg = rs.phase_segments(odd); flags = rs.phase_flags(sg, rs.phase_stats(odd, sg), base)
    assert 0 not in flags and set(flags[1]) == {"dur", "fmax"}
    assert rs.phase_flags(sg, rs.phase_stats(odd, sg), {}) == {}


def test_full_process_parts():
    import run_tracker as rt
    t = rt.RunTracker()
    for ph, part, step, num, text in (("9 붓기: 기울이기", "붓기", 9, 9, "붓기: 기울이기"), ("lid_3 뚜껑 잡기", "뚜껑 닫기", 3, 103, "뚜껑 잡기"),
                                      ("shake_2 흔들기", "섞기", 2, 202, "흔들기")):
        t.on_message(json.dumps({"run": "a", "event": "alive", "name": "full_process", "phase": ph}))
        c = t.snapshot()["cur"]
        assert (c["part"], c["step"], c["num"], c["text"]) == (part, step, num, text)
    t2 = rt.RunTracker()                                         # 다른 작업이면 부분 이름을 붙이지 않는다
    t2.on_message(json.dumps({"run": "b", "event": "alive", "name": "pour_move", "phase": "9 붓기"}))
    assert t2.snapshot()["cur"]["part"] is None
    rows = [{"t": 0.0, "joints": [0] * 6, "phase": "27 복귀"}, {"t": 1.0, "joints": [0] * 6, "phase": "lid_1 열기"}, {"t": 2.0, "joints": [0] * 6, "phase": "lid_1 열기"}]
    segs = rs.phase_segments(rows)
    assert [(g["part"], g["step"], g["num"]) for g in segs] == [("", 27, 27), ("lid", 1, 101)]


def test_open_part_without_number():
    import run_tracker as rt
    t = rt.RunTracker()
    t.on_message(json.dumps({"run": "a", "event": "alive", "name": "full_process", "phase": "open 뚜껑 열고 내려놓기"}))
    c = t.snapshot()["cur"]
    assert (c["part"], c["step"], c["text"]) == ("뚜껑 열기", 0, "뚜껑 열고 내려놓기")
    segs = rs.phase_segments([{"t": 0.0, "joints": [0] * 6, "phase": "open 뚜껑 열고"}, {"t": 1.0, "joints": [0] * 6, "phase": "1 붓기"}])
    assert [(g["part"], g["numbered"]) for g in segs] == [("open", False), ("", True)]


def test_weight_corr():
    import weight_store as ws
    assert abs(ws.corr([1, 2, 3], [2, 4, 6]) - 1) < 1e-9
    assert ws.corr([1, 2], [1, 2]) is None                                       # 3개 미만이면 모름

def test_weight_compare_new_estimate_against_scale(tmp_path):
    import weight_store as ws
    djt = [0, 0, 0, -0.153, -0.484, 0.024]                       # 저울 500 g 실제 실행의 값
    def it(scale, z, jt, at):
        return {"scale_g": scale, "z": z, "jt": jt, "started_at": at}
    items = [it(500, 739.4, djt, "2026-12-12 16:24:10"), it(500, 739.4, djt, "2026-12-15 09:00:00"),
             it(80, 120.0, djt, "2026-12-15 09:10:00")]          # 빈 병: 추정 범위 밖
    a = ws.compare(items)
    r = a["rows"]
    assert r[0]["fit"] and not r[1]["fit"] and abs(r[0]["est"] - 500) <= 6 and r[0]["z_only"] == 502
    assert r[2]["est"] is None
    assert a["all"]["n"] == 2 and a["new"]["n"] == 1 and abs(a["new"]["rms"] - abs(r[1]["est"] - 500)) < 1e-9
    assert abs(a["all"]["rms_z"] - 2) < 1e-9 and a["all"]["within"] == 100
    assert [(g["scale_g"], g["n"]) for g in a["groups"]] == [(80, 0), (500, 2)]
    assert a["joint_corr"][3] is None or isinstance(a["joint_corr"][3], float)
    assert ws.compare([])["all"] is None
    old = ws.compare(items[:1])
    assert old["new"] is None and any("새로 잰" in w for w in old["warnings"])


def test_full_process2_is_shown_as_full_process():
    import run_tracker as rt
    t = rt.RunTracker()
    t.on_message(json.dumps({"run": "a", "event": "alive", "name": "full_process2", "phase": "lid_3 뚜껑 쪽으로 이동"}))
    cur = t.snapshot()["cur"]
    assert (cur["label"], cur["part"]) == ("전체 과정", "뚜껑 닫기")
    run = {"stem": "20261212_160602_237402_full_process2_완료", "result": "완료"}
    assert rs.is_full_process(rs.program_key(run))
    assert rs.PROGRAM_NAMES["full_process2"] == "전체 과정"


def test_full_process_only_keeps_full_runs_including_no_container():
    ls = "\n".join(json.dumps({"type": "file", "key": f"runs/20261215/{n}.jsonl", "size": 1}, ensure_ascii=False) for n in (
        "20261215_123335_811988_full_process_통 없음", "20261215_124510_816930_full_process_중단",
        "20261212_160602_237402_full_process2_완료", "20261215_102719_765487_hyst_test_끊김",
        "20261212_131211_1234_pour_unit_완료"))
    got = rs.full_process_only(rs.parse_ls(ls))
    assert sorted(rs.program_key(r) for r in got) == ["full_process", "full_process"]      # 없어진 full_process2 기록은 뺀다
    assert [r["result"] for r in got if "통 없음" in r["key"]] == ["통 없음"]


def test_weight_compare_all_lifts():
    import weight_store as ws
    def it(scale, z, bottle="A", same=True, below=False, note="", program="pour_target"):
        return {"scale_g": scale, "z": z, "jt": None, "started_at": "2026-12-15 10:00:00", "bottle": bottle,
                "same": same, "below": below, "note": note, "program": program}
    a = ws.compare([it(400, 405, "B"), it(None, 300, "B"), it(600, 500, "B", note="입력 확인 안 됨"),
                    it(400, 402, "A", below=True), it(400, 624.4, "A")])
    r = a["rows"]
    assert [x["est"] for x in r] == [405, 300, 500, 402, 400]        # 저울이 없거나 의심스러워도 추정은 한다
    assert [x["used"] for x in r] == [True, False, False, True, True]   # 오차에는 저울이 있고 의심스럽지 않은 것만
    assert a["all"]["n"] == 3 and [g["scale_g"] for g in a["groups"]] == [400]
    assert any("B " in w and "1건" in w for w in a["warnings"])          # 병·방식별 치우침을 따로 알린다


def test_weight_load_lifts_matches_the_csv_script():
    import weight_store as ws
    got = ws.load_lifts(collect=lambda: [
        {"when": "2026-12-15 10:00:00", "program": "full_process", "bottle": "A", "same": True, "below": False,
         "z": 524.5, "djt": [0.0] * 6, "scale": None, "note": "", "run": "x"},
        {"when": "2026-12-15 09:00:00", "program": "weigh_lift", "bottle": "B", "same": True, "below": False,
         "z": None, "djt": None, "scale": 400, "note": "", "run": "y"}])
    assert len(got) == 1 and got[0]["scale_g"] is None and got[0]["z"] == 524.5 and got[0]["started_at"].startswith("2026-12-15")


def test_weight_compare_uses_torque_formula_only_for_the_motion_it_was_fit_on():
    import weight_store as ws
    def it(program):
        return {"scale_g": 500, "z": 739.4, "jt": [0, 0, 0, -0.153, -0.484, 0.024], "started_at": "2026-12-13 10:00:00",
                "bottle": "A", "same": False, "below": False, "note": "", "program": program}
    r = ws.compare([it("pour_unit"), it("pour_move")])["rows"]
    assert r[0]["method"] == "z+jt" and r[1]["method"] == "z" and r[1]["est"] == 502



def _steps_db(tmp_path):
    import sqlite3
    p = str(tmp_path / "pour.db")
    db = sqlite3.connect(p)
    db.execute("CREATE TABLE pour_runs (run_id TEXT, j5_g REAL)")
    db.execute("CREATE TABLE pour_target_steps (run_id TEXT, step INTEGER, at TEXT, end_deg REAL, stop_deg REAL, est_g REAL, est_src TEXT, "
               "est_j5_g REAL, est_fz_g REAL, j4_mnm REAL, j5_mnm REAL, j6_mnm REAL, scale_g REAL, scale_poured_g REAL)")
    db.execute("INSERT INTO pour_runs VALUES ('r1', 0.355)")
    for step, at, stop, est, j5, fz, sc in ((1, "12-14 10:00:01", 126.0, 100.0, 300.0, 70.0, 90.0), (2, "12-14 10:00:20", 125.0, 130.0, 350.0, 110.0, 120.0),
                                            (3, "12-14 10:00:40", 126.5, 125.0, 340.0, 105.0, None)):
        db.execute("INSERT INTO pour_target_steps VALUES ('r1', ?, ?, 127.0, ?, ?, 'j5', 0, ?, 0, ?, 0, NULL, ?)", (step, at, stop, est, fz, j5, sc))
    db.commit(); db.close()
    return p


def test_j5_steps_show_gain_per_attempt_and_angle(tmp_path):
    import j5_store as js
    rows = js.with_increments(js.load_steps(_steps_db(tmp_path)))
    assert [r["step"] for r in rows] == [1, 2, 3]
    assert [r["gain"] for r in rows] == [100.0, 30.0, -5.0]             # 시도마다 늘어난 양 (누적의 차이)
    assert [r["scale_gain"] for r in rows] == [90.0, 30.0, None]        # 저울 값이 없는 시도는 비움
    assert rows[1]["angle"] == 125.0


def test_j5_summary_fits_coefficient_and_compares_errors(tmp_path):
    import j5_store as js
    sm = js.summary(js.load_steps(_steps_db(tmp_path)))
    assert sm["n"] == 2 and sm["total"] == 3 and sm["coef_now"] == 0.355
    assert abs(sm["coef_fit"] - (300 * 90 + 350 * 120) / (300 ** 2 + 350 ** 2)) < 1e-9
    assert abs(sm["j5"]["bias"] - ((0.355 * 300 - 90) + (0.355 * 350 - 120)) / 2) < 1e-9
    assert sm["fz"]["bias"] == ((70 - 90) + (110 - 120)) / 2
    assert js.load_steps(str(tmp_path / "none.db")) == []


def test_weight_by_bottle_groups_by_how_it_was_estimated():
    import weight_store as ws
    def it(bottle, z, scale, **kw):
        return dict({"scale_g": scale, "z": z, "jt": None, "started_at": "2026-12-15 10:00", "bottle": bottle, "program": "pour_unit"}, **kw)
    a = ws.compare([it("A", 500.0, 400.0), it("A", 520.0, 400.0, same=True, below=True), it("B", 500.0, 450.0, same=True), it("B", 500.0, None)])
    g = ws.by_bottle(a["rows"])
    assert [x["how"] for x in g["A"]["groups"]] == ["Z 보정식 (Z−174)÷1.126", "Z 힘 그대로 (같은 자세 빈손)"] or len(g["A"]["groups"]) == 2
    assert len(g["A"]["rows"]) == 2 and len(g["B"]["rows"]) == 1                      # 저울 값 없는 줄은 오차에 안 넣음
    assert g["B"]["groups"][0]["how"] == "Z 힘 그대로 (같은 자세 빈손)" and abs(g["B"]["groups"][0]["bias"] - 50.0) < 1e-9


def test_j5_first_attempt_and_method(tmp_path):
    import sqlite3, j5_store as js
    assert js.method_of("A", "2026-12-15 13:00") == "A 토크 식" and js.method_of("A", "2026-12-15 11:00") == "A Z 보정식"
    assert js.method_of("B", "2026-12-15 11:00") == "B Z 그대로" and js.method_of("B", "2026-12-13 10:00") == "B Z 보정식"
    p = tmp_path / "pour.db"
    db = sqlite3.connect(p)
    db.execute("CREATE TABLE pour_runs (run_id TEXT, started_at TEXT, note TEXT, a_robot_g REAL, b_robot_g REAL, a_before_g REAL, b_before_g REAL, j5_g REAL)")
    db.execute("CREATE TABLE pour_target_steps (run_id TEXT, step INT, at TEXT, end_deg REAL, stop_deg REAL, est_g REAL, est_src TEXT, est_j5_g REAL, est_fz_g REAL,"
               " j4_mnm REAL, j5_mnm REAL, j6_mnm REAL, scale_g REAL, scale_poured_g REAL)")
    db.execute("INSERT INTO pour_runs VALUES ('target_20261215_110000_B','2026-12-15 11:00:00','pour_target B 120.0g',700,550,NULL,500,0.355)")
    db.execute("INSERT INTO pour_target_steps VALUES ('target_20261215_110000_B',1,'2026-12-15 11:00:05',121.5,121.5,12,'j5',12,20,0,34,0,NULL,NULL)")
    db.execute("INSERT INTO pour_target_steps VALUES ('target_20261215_110000_B',2,'2026-12-15 11:00:30',122.5,NULL,40,'j5',40,50,0,100,0,NULL,NULL)")
    db.commit(); db.close()
    f = js.load_firsts(js.load_steps(str(p)), str(p))
    assert len(f) == 1 and f[0]["bottle"] == "B" and f[0]["weight"] == 550 and f[0]["scaled"] is True
    assert f[0]["angle1"] == 121.5 and f[0]["poured1"] == 12 and f[0]["n"] == 2 and f[0]["method"] == "B Z 그대로"
