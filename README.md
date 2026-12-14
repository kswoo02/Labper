# 랩퍼 (Labper = lab + helper)

협동로봇이 실험실 병 작업을 대신하는 프로젝트입니다.
두산 M0609 로봇팔과 OnRobot RG2 그리퍼로 **뚜껑 열기 → 붓기 → 뚜껑 닫기 → 섞기**를 자동으로 합니다.
웹과 HMI 화면에서 작업을 시작하고 상태를 볼 수 있습니다.

- 환경: ROS2 Jazzy, Ubuntu 24.04, doosan-robot2
- 안전: 충돌하면 멈췄다가 확인 후 이어서 함 / 시작 전에 통이 없으면 시작하지 않음

| 폴더 | 내용 |
|---|---|
| `labper/src/labper` | 로봇 동작 (뚜껑 열기·닫기, 붓기, 섞기, 통합 실행). 12-14 rokey 를 합침 |
| `labper` | 실행·작업 기록 (work.log, run_logs, logs) |
| `hmi` | 조작 화면 (PyQt5) |
| `backend`, `frontend` | 웹 서버와 웹 화면 |
| `docs` | 측정 기록, 접속 방법 |

> 임시 소개입니다. 최종 README 는 나중에 다시 씁니다.
