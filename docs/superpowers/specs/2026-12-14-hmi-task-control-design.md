# HMI 작업 시작·중단·이어서, HMI 로그 저장 (2026-12-14)

교안 "로봇 HMI 에 들어가는 기능"의 제어(START/STOP)와 로그 보관을 채운다. 사용자 승인: 대화.

## 방식
- HMI -> `/labper/cmd` -> 로봇 노트북의 `rokey web_runner` -> `full_process2 nonstop part=..` (웹과 같은 길).
  HMI 에서 labper/rokey 코드를 직접 부르는 방법은 이 PC 에 rokey 가 없어 버렸다.
- 충돌 복구는 `origin/collision-resume` 의 `collision.py`. 터미널 Enter 대신 화면에서 답할 수 있게,
  환경변수 `LABPER_RESUME_FILE` 이 있으면 `[RESUME_WAIT]` 줄을 내고 그 파일이 생길 때까지 기다린다.
  stdin 은 계속 닫아 두어 다른 확인 질문에 잘못 답하는 일이 없게 한다.
- HMI 가 보낸 시작(`"resume": true`)에만 이 환경변수를 준다. 웹에서 시작하면 예전처럼 '중단'으로 끝난다.

## 화면 (대시보드 '현재 작업' 칸)
부분 선택(열기·붓기·닫기·섞기), 작업 시작(확인 창), 복구하고 이어서(주변 확인 창), 작업 중단(잠금과 무관).
HMI 비상정지는 도는 작업에도 중단을 보낸다.

## HMI 로그
알람 화면의 줄을 `hmi/logs/hmi_<시작시각>.log` 에 바로 쓰고, 5분마다와 닫을 때 MinIO `hmi_logs/` 에 올린다.

## 하지 않는 것
키보드 조그, 거리 센서, 웹 화면의 이어서 버튼.
