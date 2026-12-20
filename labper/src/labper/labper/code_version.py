# -*- coding: utf-8 -*-
"""지금 도는 labper 코드의 버전: labper/src 를 마지막으로 바꾼 커밋 앞 8자. 저장 안 된 수정이 있으면 뒤에 '+'. 모르면 빈 글.
문서나 기록만 바뀐 커밋은 버전을 바꾸지 않는다 (다시 켤 필요가 없으므로).
 - 빌드된 설치본: 빌드할 때 setup.py 가 적어 둔 _version.py 를 읽음 (저장소가 새것이어도 설치본은 옛것일 수 있음)
 - 저장소에서 바로 도는 프로그램(웹 서버, HMI): 켤 때 git 에 물음
프로그램을 켤 때 한 번만 부를 것: 나중에 부르면 도는 코드가 아니라 그때의 저장소 버전이 나온다."""
import os
import subprocess

HERE = os.path.dirname(os.path.abspath(__file__))


def from_git(folder):
    """folder(저장소 안) 에서 labper/src 의 버전"""
    def git(*args):
        return subprocess.run(["git", "-C", folder, *args], capture_output=True, text=True, timeout=5, check=True).stdout.strip()
    try:
        src = os.path.join(git("rev-parse", "--show-toplevel"), "labper", "src")
        commit = git("log", "-1", "--format=%H", "--", src)[:8]
        return commit + ("+" if commit and git("status", "--porcelain", "-uno", "--", src) else "")
    except (OSError, subprocess.SubprocessError):
        return ""


def code_version(here=HERE):
    if os.path.exists(os.path.join(here, "..", "setup.py")):      # 저장소의 소스 (설치본 옆에는 setup.py 가 없음)
        return from_git(here)
    try:
        from labper._version import VERSION
        return VERSION
    except ImportError:
        return ""
