# 시스템에서 아쉬운 점과 개선 (2026-12-19 점검, 12-20 개선)

보안과 로봇 동작(붓기 정확도 등)은 빼고 시스템 구조만 본다.

| 약한 곳 | 왜 문제인가 | 개선 |
|---|---|---|
| 적용이 수동 | push, pull, 빌드, 재시작을 두 PC 에서 따로 했다. 12-19 에 HMI 만 옛 코드로 남아 있었다 | 정한 순서로 하고 버전으로 확인한다 (아래) |
| 두 PC 에서 따로 수정 | 12-19 에 같은 통합 작업이 두 PC 에서 각각 진행돼 손으로 합쳤다 | 고치기 전에 pull, 끝나면 바로 커밋·push 한다. 적용 전에 `git status` 로 확인한다 |
| 어떤 버전이 도는지 안 보임 | 화면만 봐서는 새 코드인지 옛 코드인지 알 수 없었다 | 두 PC 의 `labper` 코드가 다르면 웹 화면과 HMI 로그에 "코드 버전이 다릅니다" 가 뜬다 |
| 공통 기능의 위치 | 로봇 정지와 CSV 기록이 `pour_move.py` 에 있어, 이 파일을 고치면 여러 단계가 영향을 받았다 | `robot_common.py` 로 옮겼다 (내용은 그대로) |
| 붓기 기록이 세 군데 | CSV, `pour.db`, PostgreSQL 에 나뉘어 있어 서로 어긋날 수 있다 | 기준을 정했다 (아래). 코드는 바꾸지 않았다 |

## 적용 순서

로봇이 쉬고 있을 때 하나씩 한다. 앞 단계가 잘 안 되면 멈추고 본다.

1. 관제 PC: 커밋 안 된 수정이 없는지 `git status` 로 보고 `git pull --ff-only`
2. 로봇 PC: `git pull --ff-only` 후 `cd labper && colcon build --packages-select labper_msgs labper`
3. 관제 PC: `pm2 restart rd2-collector rd2-backend`
4. 로봇 PC: 켜 둔 `labper.launch.py` 와 HMI 를 껐다가 다시 켠다. 끄지 않으면 옛 코드가 계속 돈다
5. 웹 화면에 "코드 버전이 다릅니다" 가 없는지 본다

## 버전

버전은 `labper/src` 를 마지막으로 바꾼 커밋의 앞 8자이다. 뒤의 `+` 는 저장 안 된 수정이 있다는 뜻이다.
문서만 바뀐 커밋은 버전을 바꾸지 않는다. `backend`, `hmi`, `frontend` 만 바뀐 것도 이 버전으로는 알 수 없다.

## 붓기 기록의 기준

| 저장소 | 역할 |
|---|---|
| PostgreSQL (관제 PC) | **기준.** 조회, 통계, 보고는 여기서 한다 |
| `labper/logs/*.csv` (로봇 PC) | 로봇이 먼저 쓰는 원본 줄. `cup_pour` 가 각도와 무게를 고칠 때 읽으므로 지우면 안 된다 |
| `backend/data/pour.db` (로봇 PC) | 예비 사본. PostgreSQL 에 못 올라간 줄을 채울 때 쓴다 |

수집기가 꺼져 있던 동안의 기록은 PostgreSQL 에 없다. 로봇 PC 에서 아래 명령으로 채운다. 여러 번 해도 겹치지 않는다. 올리려면 접속 주소와 드라이버가 필요하다 (`docs/postgres-access.md`).

```bash
ros2 run labper pg_import --check     # 올릴 개수만 봄
ros2 run labper pg_import
```
