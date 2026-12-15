"""알람 로그 문구를 만든다 (Qt 를 모른다): 반복 경고 묶기, 당시 상황, 수신 끊김의 이유."""


class Collapser:
    """같은 경고가 window 초 안에 되풀이되면 처음 한 번만 적고, 멈추면(또는 every 초마다) 몇 번 더 났는지 한 줄로 적는다.
    ERROR 는 묶지 않는다 (부르는 쪽에서 WARN 만 넣는다)."""

    def __init__(self, window=30.0, every=300.0):
        self.window, self.every = window, every
        self.open = {}                      # 문구 -> [처음, 마지막, 안 적은 횟수]

    def add(self, msg, now):
        """지금 적을 줄들."""
        e = self.open.get(msg)
        if e and now - e[1] <= self.window:
            e[1], e[2] = now, e[2] + 1
            return []
        out = self._summary(msg, e) if e else []
        self.open[msg] = [now, now, 0]
        return out + [msg]

    def flush(self, now):
        out = []
        for msg, e in list(self.open.items()):
            if now - e[1] > self.window:
                out += self._summary(msg, self.open.pop(msg))
            elif e[2] and now - e[0] >= self.every:
                out += self._summary(msg, e)
                e[0], e[2] = now, 0
        return out

    def flush_all(self):
        out = [line for msg, e in self.open.items() for line in self._summary(msg, e)]
        self.open = {}
        return out

    @staticmethod
    def _summary(msg, e):
        return [f"같은 경고 {e[2]}번 더 ({e[1] - e[0]:.0f}초 동안): {msg}"] if e[2] else []


def context(job, state_name, mode):
    """WARN/ERROR 뒤에 붙일 당시 상황. job: (제목, 설명) 또는 None."""
    what = f"{job[0]} {job[1]}" if job else "없음"
    return f" [작업: {what} | 로봇: {state_name} | {'자동' if mode == 'AUTO' else '수동'}]"


def rx_reason(now, topic, posj, posx):
    """화면 데이터가 끊긴 이유. 마지막으로 받은 시각들(monotonic, 0 = 받은 적 없음) -> 문구, 끊기지 않았으면 ''."""
    ago = lambda t: f"{now - t:.0f}초째" if t else "한 번도"
    if now - topic >= 1.0:
        return f"관절 토픽 joint_states 가 {ago(topic)} 안 들어옴"
    late = [f"{name} {ago(t)}" for name, t in (("get_current_posj", posj), ("get_current_posx", posx)) if now - t > 3.0]
    return f"토픽은 들어오지만 컨트롤러 서비스 응답 없음: {', '.join(late)}" if late else ""
