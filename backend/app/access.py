"""웹 서버에 누가 명령할 수 있는가: 로그인과 출처 확인.

비밀번호는 환경변수 RD2_WEB_PASSWORD (.env). 없으면 로그인 없이 예전처럼 열려 있다 (시작할 때 서버 로그에 알림).
웹 화면은 로그인하면 쿠키를 받고, HMI 는 Authorization: Bearer <비밀번호> 를 보낸다. 로그인은 서버를 다시 켜면 풀린다.
비상정지는 로그인하지 않아도 받는다 (급할 때 막히면 안 됨). http 라 암호화되지 않으니 믿을 수 있는 네트워크에서만 쓴다."""
import hmac
import os
import secrets

COOKIE = "rd2_session"


class Access:
    def __init__(self, password=None):
        self.password = os.environ.get("RD2_WEB_PASSWORD", "") if password is None else password
        self._sessions = set()

    def _right(self, text):
        return hmac.compare_digest(text.encode("utf-8"), self.password.encode("utf-8"))

    def login(self, password):
        """맞으면 쿠키 값, 틀리면 None."""
        if not self.password or not self._right(password):
            return None
        token = secrets.token_urlsafe(32)
        self._sessions.add(token)
        return token

    def allowed(self, conn):
        """conn: Request 또는 WebSocket. 로그인했거나 비밀번호를 안 쓰면 True."""
        if not self.password or conn.cookies.get(COOKIE) in self._sessions:
            return True
        kind, _, text = conn.headers.get("authorization", "").partition(" ")
        return kind == "Bearer" and self._right(text)


def same_origin(conn):
    """다른 사이트의 페이지가 사용자의 브라우저로 보낸 것이 아니면 True. Origin 이 없으면(HMI·curl) 통과."""
    origin = conn.headers.get("origin")
    return not origin or origin.split("://", 1)[-1] == conn.headers.get("host")
