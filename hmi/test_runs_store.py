"""runs_store 시험 (서버 없이). 실행: cd hmi && python3 -m pytest test_runs_store.py"""
import math
import json
import io
import urllib.error

import runs_store as rs

LS = "\n".join(json.dumps(o) for o in [
    {"status": "success", "type": "file", "size": 120, "key": "runs/20261211/20261211_203000_slot_move_완료.jsonl", "lastModified": "x"},
    {"status": "success", "type": "file", "size": 10, "key": "runs/20261210/20261210_101500_lid_open_오류.jsonl"},
    {"status": "success", "type": "folder", "key": "runs/20261211/"},
    {"status": "success", "type": "file", "size": 5, "key": "runs/x.txt"},
]) + "\nnot json\n"


def parse(text):
    """저장소 목록 글 -> 서버가 하듯 파일만 골라 parse_runs 로"""
    out = []
    for line in text.splitlines():
        try:
            o = json.loads(line)
        except ValueError:
            continue
        if o.get("type") == "file":
            out.append({"key": o["key"], "size": o.get("size", 0), "modified": o.get("lastModified", "")})
    return rs.parse_runs(out)


def test_parse_ls_newest_first_and_filters():
    runs = parse(LS)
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


def test_setting_from_env_then_file_then_default(tmp_path):
    f = tmp_path / "env"
    f.write_text("RD2_API_URL='http://file:1'\n")
    get = lambda env, path: rs.setting("RD2_API_URL", "http://default", env, str(path))
    assert get({"RD2_API_URL": "http://env"}, f) == "http://env"
    assert get({}, f) == "http://file:1" and get({}, tmp_path / "none") == "http://default"


def test_server_errors_become_short_messages():
    def refuse(req, timeout):
        raise urllib.error.HTTPError(req.full_url, 503, "x", {}, io.BytesIO('{"message": "기록을 읽지 못했습니다"}'.encode()))

    def down(req, timeout):
        raise urllib.error.URLError("connection refused 127.0.0.1")
    for opener, text in ((refuse, "기록을 읽지 못했습니다"), (down, "서버에 연결하지 못했습니다")):
        try:
            rs.RunStore("http://x", opener).list_runs()
            assert False
        except rs.RunStoreError as e:
            assert str(e) == text


def test_run_name_is_escaped_in_the_address():
    seen = []

    def opener(req, timeout):
        seen.append(req.full_url)
        return io.BytesIO(b"")
    rs.RunStore("http://x/", opener).fetch({"key": "runs/20261215/20261215_1_통 없음.jsonl"})
    assert seen[0].startswith("http://x/api/runs/20261215_1_%") and " " not in seen[0]


def test_parse_ls_hides_test_runs():
    text = "\n".join([
        '{"status":"success","type":"file","size":1,"key":"runs/99990101/99990101_000000_테스트_완료.jsonl"}',
        '{"status":"success","type":"file","size":1,"key":"runs/20261211/20261211_212938_67915_sig_test_완료.jsonl"}',
        '{"status":"success","type":"file","size":1,"key":"runs/20261212/20261212_101500_slot_move_완료.jsonl"}'])
    assert [r["name"] for r in parse(text)] == ["20261212_101500_slot_move_완료.jsonl"]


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


def test_parse_ls_hides_aborted_pour_and_key_move():
    text = "\n".join([
        '{"type":"file","size":1,"key":"runs/20261212/20261212_100000_1_pour_move_중단.jsonl"}',
        '{"type":"file","size":1,"key":"runs/20261212/20261212_100100_2_pour_move_완료.jsonl"}',
        '{"type":"file","size":1,"key":"runs/20261212/20261212_100200_3_lid_open_중단.jsonl"}',
        '{"type":"file","size":1,"key":"runs/20261212/20261212_100300_4_key_move_오류.jsonl"}'])
    assert sorted(r["name"] for r in parse(text)) == ["20261212_100100_2_pour_move_완료.jsonl", "20261212_100200_3_lid_open_중단.jsonl"]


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
    got = rs.full_process_only(parse(ls))
    assert sorted(rs.program_key(r) for r in got) == ["full_process", "full_process"]      # 없어진 full_process2 기록은 뺀다
    assert [r["result"] for r in got if "통 없음" in r["key"]] == ["통 없음"]


def test_fetch_many_gets_all_and_remembers(monkeypatch):
    calls = []

    def fake(self, path, body=None, timeout=30):
        calls.append(path)
        return b'{"t": 1, "joints": [0, 0, 0, 0, 0, 0]}'
    monkeypatch.setattr(rs.RunStore, "request", fake)
    monkeypatch.setattr(rs, "_texts", {})
    s = rs.RunStore("http://x")
    runs = [{"key": f"runs/{i}.jsonl", "size": 1, "modified": "m"} for i in range(9)]
    assert list(s.fetch_many(runs)) == [r["key"] for r in runs] and len(calls) == 9
    s.fetch_many(runs)
    assert len(calls) == 9                                  # 다시 받지 않는다
    s.fetch_many([dict(runs[0], size=2)])
    assert len(calls) == 10                                 # 파일이 바뀌면 다시 받는다
    assert s.fetch_many([]) == {}


def test_hand_and_wipe_parts_are_named():
    assert rs.split_phase_name("handover 잡지 마세요 · 힘 재는 중") == ("hand", 0, 0, "잡지 마세요 · 힘 재는 중")
    assert rs.split_phase_name("wipe_11 문지르기")[:2] == ("wipe", 11)
    assert rs.PART_LABEL["hand"] == "건네기" and rs.PART_BASE["wipe"] > rs.PART_BASE["hand"] > rs.PART_BASE["shake"]


def test_progress_percent_uses_time_not_step_number():
    # 붓기 1~2 단계(각 100 s), 뚜껑 닫기 101(50 s), 섞기 201(50 s): 전체 300 s. 번호 최댓값(201)으로 나누면 붓기가 1 % 로 나오던 것
    prof = {1: 100.0, 2: 100.0, 101: 50.0, 201: 50.0}
    assert rs.progress_percent(prof, 1, 0.0) == 0
    assert rs.progress_percent(prof, 1, 50.0) == 16
    assert rs.progress_percent(prof, 2, 0.0) == 33
    assert rs.progress_percent(prof, 101, 25.0) == 75
    assert rs.progress_percent(prof, 201, 999.0) == 99       # 끝났다는 신호 전에는 100 을 넘기지 않음
    assert rs.progress_percent({}, 1, 5.0) is None and rs.progress_percent(prof, None, 5.0) is None


def test_tracker_uses_fields_from_robot():
    import run_tracker as rt
    t = rt.RunTracker()
    t.on_message(json.dumps({"run": "r", "event": "alive", "name": "full_process", "phase": "lid_3 잡기",
                             "part": "lid", "step": 3, "text": "잡기", "total": 8}), now=1.0)
    t.on_message(json.dumps({"run": "r", "event": "alive", "name": "full_process"}), now=2.0)      # 단계 없이 와도 그대로
    c = t.snapshot(now=2.0)["cur"]
    assert (c["part"], c["step"], c["total"], c["num"], c["text"]) == ("뚜껑 닫기", 3, 8, 103, "잡기")
