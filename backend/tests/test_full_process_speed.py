"""full_process speed= : 이동은 빨라지고(든 이동도 full_fast 값까지), 무게 재기·붓기·돌리기·닿기 속도는 그대로여야 한다."""
import sys
import re
from pathlib import Path

import pytest

full_process = pytest.importorskip("labper.full_process")
from labper import lid_close, lid_common, lid_open, pour_move, shake_move  # noqa: E402

MODS = (lid_open, lid_close, pour_move, shake_move)
KEEP = ("VEL_J", "ACC_J", "FAST", "SLOW", "CARRY", "WEIGH_J", "WEIGH_LINE", "POUR_SLOW", "POUR_DOWN", "TWIST_VEL", "DOWN_VEL")


@pytest.fixture(autouse=True)
def restore():
    from labper import full_fast
    old = [(m, m.FREE_J, m.FREE_LINE) for m in MODS]
    vals = [(m, {n: getattr(m, n) for n in v}) for m, v in full_fast.FAST_VALUES]
    yield
    for m, j, l in old:
        m.FREE_J, m.FREE_LINE = j, l
    for m, v in vals:
        for n, x in v.items():
            setattr(m, n, x)
    full_process.FAST_DONE = False


def test_default_is_the_same_as_before():
    assert all(m.FREE_J == m.VEL_J and m.FREE_LINE == m.FAST for m in MODS)


def test_speed_100_moves_fast_but_keeps_the_work_slow():
    work = ("WEIGH_J", "WEIGH_LINE", "POUR_SLOW", "POUR_DOWN", "TWIST_VEL", "DOWN_VEL", "TURN_VEL", "TURN_LINE", "TURN_ACC", "TAP_VEL")
    before = {(m.__name__, k): getattr(m, k) for m in MODS for k in work if hasattr(m, k)}
    full_process.set_speed("100")
    assert all((m.FREE_J, m.FREE_LINE) == (90.0, 1000.0) for m in MODS)
    assert pour_move.CARRY == 300 and pour_move.SLOW == 200 == shake_move.SLOW and shake_move.FAST == 1000 and lid_open.FAST == 1000
    assert before == {(m.__name__, k): getattr(m, k) for m in MODS for k in work if hasattr(m, k)}


def test_speed_is_not_raised_twice_under_full_fast():
    full_process.FAST_DONE = True
    full_process.set_speed("50")
    assert pour_move.CARRY == 120 and (pour_move.FREE_J, pour_move.FREE_LINE) == (45.0, 500.0)


def test_never_slower_than_before():
    full_process.set_speed("1")
    assert all((m.FREE_J, m.FREE_LINE) == (m.VEL_J, m.FAST) for m in MODS)


@pytest.mark.parametrize("bad", ["0", "101", "abc", "nan", ""])
def test_bad_values_stop(bad):
    with pytest.raises(SystemExit):
        full_process.set_speed(bad)


def test_fast_values_are_not_used_while_holding():
    for m in MODS:
        for line in Path(m.__file__).read_text(encoding="utf-8").splitlines():
            if re.search(r"carry\(|settle\(\)|weigh|든 채|들고", line):
                assert not re.search(r"FREE_(J|LINE)\)|free=True", line), line


def test_fast_descent_ends_above_the_cup_and_the_bottle():
    from labper import cup_pour
    with cup_pour.full_coords():
        assert cup_pour.GRIP_TO_LIP + 30 <= pour_move.NEAR_UP < pour_move.LIFT
    assert pour_move.NEAR_UP == 160.0
    assert pour_move.MOUTH_Z - shake_move.BODY_X[2] + 30 <= shake_move.NEAR_UP < shake_move.LIFT


def test_full_fast_keeps_pour_weigh_turn_and_touch():
    from labper import full_fast
    mods = [m for m, _ in full_fast.FAST_VALUES]
    old = [(m, {n: getattr(m, n) for n in v}) for m, v in full_fast.FAST_VALUES]
    keep = ("POUR_SLOW", "POUR_DOWN", "WEIGH_J", "WEIGH_LINE", "TWIST_VEL", "DOWN_VEL", "TURN_VEL", "TURN_LINE", "TURN_ACC")
    before = {(m.__name__, k): getattr(m, k) for m in mods for k in keep if hasattr(m, k)}
    try:
        full_fast.apply(1.0)
        assert before == {(m.__name__, k): getattr(m, k) for m in mods for k in keep if hasattr(m, k)}
        assert pour_move.CARRY == 300 and shake_move.FAST == 1000 and pour_move.SLOW == 200 and lid_common.TURN_LINE == 20 == lid_common.TURN_ACC
    finally:
        for m, v in old:
            for n, x in v.items():
                setattr(m, n, x)


@pytest.mark.parametrize("args, vel", [([], "vel=350"), (["part=wipe"], "vel=350"), (["part=pour"], None), (["vel=80"], "vel=80"), (["speed=50"], "vel=350")])
def test_full_fast_rubs_faster_only_when_wiping(monkeypatch, args, vel):
    from labper import full_fast
    monkeypatch.setattr(full_fast, "apply", lambda k: None)
    monkeypatch.setattr(full_process, "main", lambda: None)
    monkeypatch.setattr("sys.argv", ["full_fast", *args])
    full_fast.main()
    import sys
    assert [a for a in sys.argv if a.startswith("vel=")] == ([vel] if vel else [])


def test_wipe_speed_is_350_unless_given():
    src = Path(full_process.__file__).read_text(encoding="utf-8")
    assert full_process.RUB == 350 and '    if "wipe" in chosen:\n        wkeys.setdefault("vel", f"{RUB:g}")' in src


def test_scale_option_asks_cup_weights(monkeypatch):
    answers = iter(["abc", "5", "190", ""])
    monkeypatch.setattr("builtins.input", lambda prompt="": next(answers))
    assert full_process.ask_cup_scale({"A": 50.0, "C": 50.0}) == {"A": 190.0, "C": None}
    answers2 = iter(["50"])                   # 12-17: 모자란 값도 받고 경고만 (전엔 말없이 다시 물었음)
    monkeypatch.setattr("builtins.input", lambda prompt="": next(answers2))
    assert full_process.ask_cup_scale({"A": 100.0}) == {"A": 50.0}


def test_scale_pours_ask_the_scale_instead_of_running_alone():
    import inspect
    from labper import cup_pour
    src = inspect.getsource(cup_pour.run_full)
    assert "alone=scale is None" in src and "cup_weigh.csv" in src


@pytest.mark.parametrize("args", [["part=pour", "a=50"], ["part=lid"], ["part=shake"], ["part=pour", "a=50", "scale"]])
def test_parts_without_wipe_start(monkeypatch, args):
    """12-16: 걸레 350 기본값을 넣으며 wipe 없는 part 가 '걸레질 옵션 vel' 오류로 시작도 못 했음"""
    monkeypatch.setattr("sys.argv", ["full_process", *args, "nonstop"])
    monkeypatch.setattr("builtins.input", lambda prompt="": "")
    monkeypatch.setattr(full_process.rclpy, "init", lambda **k: (_ for _ in ()).throw(SystemExit("여기까지 옴")))
    with pytest.raises(SystemExit) as e:
        full_process.main()
    assert str(e.value) == "여기까지 옴"


def test_brief_screen_shows_only_weight_lines_and_prompts(tmp_path, monkeypatch):
    import io
    from labper import run_log
    monkeypatch.setattr(run_log, "LOG_DIR", str(tmp_path))
    screen = io.StringIO()
    monkeypatch.setattr("sys.stdout", screen)
    log = run_log.Log("t")
    log.brief = full_process.SCALE_SHOW
    print("[3/13] A 잡기")
    print("   비교 (병 포함): 저울 114 g | 관절 125 g")
    print("   │    1 │  86.5° │     8 g │           88 g │   85 │   -3 │")
    log.write("   받는 병 저울 값: ")
    log.flush()
    log.close("완료")
    out = screen.getvalue()
    assert "A 잡기" not in out and "비교 (병 포함)" not in out and "│    1 │" in out and "받는 병 저울 값: " in out
    assert "A 잡기" in next(tmp_path.glob("*_완료.log")).read_text(encoding="utf-8")


def test_screen_hides_test_values_but_never_warnings(tmp_path, monkeypatch):
    """12-20 사용자: 화면에는 필요한 것만. 파일에는 다 남고, 경고·사람에게 하는 말·처음 보는 글은 늘 보임"""
    import io
    from labper import run_log
    monkeypatch.setattr(run_log, "LOG_DIR", str(tmp_path))
    hidden = ["   폭 100.1 mm", "   3.0 초  Fz  -2.29 N  받친 힘     7 %", "pour_move  SLOW 200, CARRY 300, VEL_J 90, ACC_J 180",
              "   │    1 │  91.0° │", "   |---|---|", "경로 검사 중...", "툴 Tool Weight / TCP GripperDA_v1", "   67도: 0.4 Nm, 3 N, 위로 +2.3 mm, 옆으로 1.7 mm"]
    shown = ["[3/20] A 잡기", "========== [2/5] 컵 붓기 ==========", "   통: !! 없음 (그리퍼가 빈손으로 닫힘)  폭 -0.3 mm",
             "   >> 이제 통을 잡고 위로 들어 올리세요", "!! 직선 이동 중 로봇이 멈춤: 안전 정지 !!", "   복구됨 (대기, 자동 모드). 이어서 함",
             "경로 검사 실패", "   처음 보는 글", "오류로 멈춤: 툴, TCP 설정 실패", "   오른쪽으로 80도 돌림: 손가락이 뚜껑에서 미끄러짐", "컵 붓기 끝: A 79/80 g (4 번)"]
    for argv, quiet in ((["full_fast", "nonstop"], True), (["full_fast", "nonstop", "log"], False)):
        screen = io.StringIO()
        monkeypatch.setattr("sys.stdout", screen)
        monkeypatch.setattr("sys.argv", argv)

        def job():
            for line in hidden + shown:
                print(line)
            sys.stdout.write("Enter 를 누르면 진행 ")
            sys.stdout.flush()
        full_process.logged("t", job)
        out = screen.getvalue()
        assert all(x in out for x in shown) and "Enter 를 누르면 진행 " in out
        assert [x for x in hidden if x in out] == ([] if quiet else hidden)
    for f in tmp_path.glob("*.log"):
        if f.name != "all_runs.log":
            text = f.read_text(encoding="utf-8")
            assert all(x.strip() in text for x in hidden + shown)
    assert "log" in full_process.WORDS
