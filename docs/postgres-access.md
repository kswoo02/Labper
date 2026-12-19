# PostgreSQL 접속 방법

붓기·컵·단계 기록이 PostgreSQL 에 모인다. 표는 `pour_runs`, `pour_target_steps`, `cup_pours`, `csv_rows`. `cup_pours` 는 `pg_import` 를 돌릴 때만 올라가며, `method` 칸에 무게 재는 방법이 있다.
저장소가 공개라 **비밀번호는 이 문서에 적지 않는다.** 서버를 가진 팀원에게 직접 받는다.

## 1. 서버 PC (데이터를 가진 PC)

- 주소 `172.24.1.217`, 포트 **5433**, DB `rd2`, 사용자 `rokey` (2026-12-16 기준). 와이파이가 바뀌면 IP 가 달라질 수 있으니 서버 PC 에서 `hostname -I` 의 첫 번째 주소로 확인한다.
- 저장은 로봇 PC 가 `/labper/record` 로 알리면 관제 PC 의 수집기(`rd2-collector`)가 쓴다. 로봇 PC 는 접속 주소가 필요 없다.

## 2. 접속하는 PC: 연결부터 확인

```bash
ping -c 3 172.24.1.217
psql "postgresql://rokey@172.24.1.217:5433/rd2" -c "select count(*) from csv_rows"   # 비밀번호를 물으면 입력
```

안 되면 와이파이가 기기끼리의 통신을 막는 것일 수 있다(학교·회사 와이파이에서 흔함). 같은 공유기나 핫스팟을 쓴다.

## 3. 접속 주소 넣기

`backend/.env.example` 을 `backend/.env` 로 복사하고 `비밀번호` 를 채운다.
환경변수 `RD2_PG_URL` 로 줘도 된다. 없으면 PostgreSQL 저장은 조용히 꺼지고 "꺼짐 (RD2_PG_URL 없음)" 이 로그에 나온다.

- 파이썬 드라이버가 필요하다: `pip install --user psycopg2-binary`
- 이미 쌓인 기록을 올리기: `ros2 run labper pg_import --check` (개수만 셈), `ros2 run labper pg_import`
- HMI 분석 탭은 웹 서버(`GET /api/cup-pours`)에 물어 읽고, 안 되면 이 PC 의 CSV 를 읽는다. HMI PC 에는 이 주소가 필요 없다 (웹 서버 PC 에만). 서버가 다른 PC 면 `RD2_API_URL` 을 준다.
