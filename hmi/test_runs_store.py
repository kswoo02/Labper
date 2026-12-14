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


def test_pour_completed_and_by_speed():
    import pour_store as ps
    rows = {"a": {"result": "완료", "started_at": "2026-12-12 10:00:00", "carry_speed": 120.0, "motion_s": 170.0, "recv_after_g": 150.0},
            "b": {"result": "중단", "started_at": "2026-12-12 09:00:00", "carry_speed": 120.0},
            "c": {"result": "완료", "started_at": "2026-12-12 09:30:00", "carry_speed": 50.0, "motion_s": 190.0, "recv_after_g": 170.0},
            "d": {"result": "완료", "started_at": "2026-12-12 11:00:00", "carry_speed": 120.0, "motion_s": 180.0, "recv_after_g": None}}
    done = ps.completed(rows)
    assert [r["started_at"][11:16] for r in done] == ["09:30", "10:00", "11:00"]          # 중단은 빼고 시각 순
    assert ps.by_speed(done) == [(50.0, 1, 190.0, 170.0), (120.0, 2, 175.0, 150.0)]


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


def test_weight_features_and_fit(tmp_path):
    import weight_store as ws
    def row(t, ph, f=None, jt=None):
        r = {"t": t, "joints": [0] * 6, "phase": ph}
        if f: r["force"] = f
        if jt: r["jt"] = jt
        return r
    rows = [row(0, "unit_5 빈손", [0, 0, 0.2, 0, 0, 0], [0, 1, 1, 0, 0, 0]), row(1, "unit_5 빈손", [0, 0, 0.3, 0, 0, 0], [0, 2, 2, 0, 0, 0]),
            row(2, "unit_7 들기", [0, 0, -6.7, 0, 0, 0], [0, -9, -4, 0, 0, 0]), row(3, "unit_8 이동", [0, 0, 9, 0, 0, 0])]
    f = ws.features(rows)
    assert abs(f["z"] - 7.0 / ws.G * 1000) < 1e-6 and f["jt"] == [0, -11, -6, 0, 0, 0]       # 각 단계의 마지막 값만 쓴다
    assert ws.features([row(0, "unit_5 빈손", [0, 0, 0, 0, 0, 0])]) is None                    # 든 뒤 값이 없으면 None
    assert ws.corr([1, 2, 3], [2, 4, 6]) == 1.0 or abs(ws.corr([1, 2, 3], [2, 4, 6]) - 1) < 1e-9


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


def test_weight_load_db(tmp_path):
    import sqlite3, weight_store as ws
    p = tmp_path / "pour.db"
    db = sqlite3.connect(p)
    db.execute("CREATE TABLE pour_runs (run_id TEXT, started_at TEXT, result TEXT, note TEXT, a_before_g REAL, a_robot_g REAL, a_robot_gz REAL, recv_after_g REAL)")
    db.execute("INSERT INTO pour_runs VALUES ('unit_20261213_103545','2026-12-13 10:35:45','완료','pour_unit A',80,262.4,249.2,80)")
    db.execute("INSERT INTO pour_runs VALUES ('unit_20261213_103537','2026-12-13 10:35:37','중단','pour_unit A',0,NULL,NULL,NULL)")
    db.execute("INSERT INTO pour_runs VALUES ('20261212_122150','2026-12-12 12:21:50','완료','pour_move',520,NULL,NULL,NULL)")
    db.commit(); db.close()
    got = ws.load_weighed(str(p))
    assert len(got) == 1 and got[0]["file_id"] == "20261213_103545" and got[0]["scale_g"] == 80.0   # 중단·다른 프로그램은 뺀다
    assert ws.load_weighed(str(tmp_path / "없음.db")) == []


def test_tilt_probe_samples_stats_and_local_list(tmp_path):
    import tilt_store as ts
    def s(rep, way, t, tilt, dz, k):
        return {"rep": rep, "way": way, "t": t, "tilt": tilt, "j6": tilt, "f": [0.0, 0.0, -5.0], "dz_g": dz, "k": k, "bottle_g": 510.0, "mode": "cont"}
    lines = [json.dumps({"t": 1.0, "joints": [0] * 6, "probe": [s(1, "tilt", 0.1, 0, 0, 1), s(1, "hold", 2.0, 123, -4, 2)]}),
             json.dumps({"t": 1.1, "joints": [0] * 6}),
             json.dumps({"t": 1.2, "joints": [0] * 6, "probe": [s(2, "tilt", 0.1, 5, 30, 1), s(2, "hold", 2.0, 123, 88, 2), {"rep": "x"}]}),
             '{"t": 1.3, "probe": [']                                  # 쓰는 중인 마지막 줄
    got = ts.read_probe("\n".join(lines))
    assert len(got) == 4
    st = ts.stats(got)
    assert [(r["rep"], r["n"], r["hold"]) for r in st] == [(1, 2, -4.0), (2, 2, 88.0)]
    assert st[1]["max"] == 88 and st[1]["min"] == 30
    assert ts.hold_spread(st) == 92.0 and ts.hold_spread(st[:1]) is None
    for n in ("20261213_155909_1_tilt_probe_완료.jsonl", "20261213_160825_2_tilt_probe.jsonl", "20261213_1_3_pour_unit_완료.jsonl"):
        (tmp_path / n).write_text("", encoding="utf-8")
    runs = ts.local_runs(str(tmp_path))
    assert [(r["stem"][:15], r["result"]) for r in runs] == [("20261213_160825", "진행 중/미완료"), ("20261213_155909", "완료")]


def test_tilt_split_gaps_breaks_line_where_nothing_was_read():
    import tilt_store as ts
    s = [{"t": t, "k": i} for i, t in enumerate([0.0, 0.1, 0.2, 0.3, 3.2, 3.3])]
    assert [[x["k"] for x in part] for part in ts.split_gaps(s)] == [[0, 1, 2, 3], [4, 5]]
    step = [{"t": 0.0, "k": i} for i in range(3)]                     # 계단 방식: 시간 없음 -> 하나로
    assert ts.split_gaps(step) == [step] and ts.split_gaps([]) == []


def test_full_process2_is_shown_as_full_process():
    import run_tracker as rt
    t = rt.RunTracker()
    t.on_message(json.dumps({"run": "a", "event": "alive", "name": "full_process2", "phase": "lid_3 뚜껑 쪽으로 이동"}))
    cur = t.snapshot()["cur"]
    assert (cur["label"], cur["part"]) == ("전체 과정", "뚜껑 닫기")
    run = {"stem": "20261212_160602_237402_full_process2_완료", "result": "완료"}
    assert rs.is_full_process(rs.program_key(run))
    assert rs.PROGRAM_NAMES["full_process2"] == "전체 과정"
