"""도는 코드 버전 알리기"""
import os
import subprocess
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "labper", "src", "labper"))
from labper import code_version as cv      # noqa: E402
from labper.runner_status import version_differs      # noqa: E402


def test_version_follows_robot_code_only(tmp_path):
    git = lambda *a: subprocess.run(["git", "-C", str(tmp_path), "-c", "user.name=t", "-c", "user.email=t@t", *a], check=True, capture_output=True)
    git("init")
    src = tmp_path / "labper" / "src"
    src.mkdir(parents=True)
    (src / "a.py").write_text("1")
    git("add", "."); git("commit", "-m", "code")
    first = cv.from_git(str(tmp_path))
    assert len(first) == 8
    (tmp_path / "note.md").write_text("x")
    git("add", "."); git("commit", "-m", "docs")
    assert cv.from_git(str(src)) == first                   # 문서만 바뀌면 그대로
    (src / "a.py").write_text("2")
    assert cv.from_git(str(tmp_path)) == first + "+"        # 저장 안 된 수정
    assert cv.from_git(str(tmp_path / "없음")) == ""


def test_differs_only_when_both_known():
    assert version_differs("a", {"version": "b"})
    assert not version_differs("a", {"version": "a"})
    assert not version_differs("a", {"state": "idle"}) and not version_differs("a", None) and not version_differs("", {"version": "b"})
