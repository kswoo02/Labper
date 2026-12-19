


def test_signal_part_step_are_used_as_is():
    """로봇이 part/step/text 를 실어 보내면 그대로 쓰고, 옛 신호(필드 없음)는 단계 이름을 해석한다. 결과는 같다."""
    import json
    from run_tracker import RunTracker
    base = {"run": "r1", "event": "start", "name": "full_process", "phase": "lid_3 닫기"}
    views = []
    for extra in ({}, {"part": "lid", "step": 3, "text": "닫기"}):
        t = RunTracker()
        t.on_message(json.dumps({**base, **extra}, ensure_ascii=False), now=1.0)
        views.append(t.snapshot(now=2.0)["cur"])
    assert views[0]["step"] == views[1]["step"] == 3
    assert views[0]["part"] == views[1]["part"]
    assert views[0]["num"] == views[1]["num"]
