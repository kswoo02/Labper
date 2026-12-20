"""이름 모음(labper/names.py): 로봇 프로그램·웹 서버·HMI 가 같은 것을 쓰는지, 다른 파일에 다시 적지 않았는지"""
import ast
import glob
import os
import re
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "labper", "src", "labper"))
sys.path.insert(0, os.path.join(ROOT, "backend", "app"))
from labper import names      # noqa: E402

SHARED = {names.RUN_TOPIC, names.RECORD_TOPIC, names.RUNNER_TOPIC, names.CMD_TOPIC, names.ACTION, names.RESUME_SRV, names.WIPE_TOPIC}
TABLES = ("ROBOT_STATES", "STATES", "STATE_NAMES", "STEPS", "PART_LABEL", "STOPPED_STATES", "RELEASABLE_STATES", "RELEASABLE")


def sources():
    for pat in ("labper/src/labper/labper/*.py", "backend/app/*.py", "hmi/*.py"):
        for f in glob.glob(os.path.join(ROOT, pat)):
            if os.path.basename(f) != "names.py" and not os.path.basename(f).startswith("test_"):
                yield f, ast.parse(open(f, encoding="utf-8").read())


def test_ros_names_are_written_once():
    bad = [(os.path.basename(f), n.value) for f, t in sources() for n in ast.walk(t)
           if isinstance(n, ast.Constant) and isinstance(n.value, str) and n.value in SHARED]
    assert bad == [("config.py", names.RUN_TOPIC)]      # HMI 통신 상태 화면에 보여 주는 글 (구독에는 안 씀)


def test_state_tables_are_not_copied():
    for f, t in sources():
        for n in t.body:
            if isinstance(n, ast.Assign) and isinstance(n.targets[0], ast.Name) and n.targets[0].id in TABLES:
                if isinstance(n.value, ast.Dict):
                    keys = [k.value for k in n.value.keys if isinstance(k, ast.Constant)]
                    assert 5 not in keys, f"{f}: {n.targets[0].id}"
                if isinstance(n.value, ast.Tuple):
                    assert not any(isinstance(e, ast.Constant) and e.value in (5, "SAFE_STOP") for e in n.value.elts), f"{f}: {n.targets[0].id}"


def test_frontend_uses_step_key_from_server():
    for f in ("app.js", "scene.js"):
        assert "PART_ACTION" not in open(os.path.join(ROOT, "frontend", f), encoding="utf-8").read()
    from run_status import describe
    for phase, key in (("9/27 붓기", "pour"), ("lid_3 잡기", "lid"), ("handover 놓기", "hand"), ("check_1 보기", "check"), ("wipe_2 닦기", "wipe")):
        d = describe("full_process", phase)
        assert (d["action"], d["part"]) == (key, names.STEP_NAME[key])
    assert describe("lid_open", "3 잡기")["action"] is None


def test_hmi_has_color_for_every_state():
    theme = open(os.path.join(ROOT, "hmi", "theme.py"), encoding="utf-8").read()
    assert set(re.findall(r'STATE_SHORT\["(\w+)"\]', theme)) == set(names.STATE_SHORT)


def test_keys():
    assert names.MIX_KEYS == ("open", "pour", "lid", "shake", "hand") and names.PART_KEYS == names.MIX_KEYS + ("wipe",)
    assert names.state_keys(names.RELEASABLE_STATES) == ("SAFE_OFF", "SAFE_STOP")
