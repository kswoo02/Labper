# 랩퍼(Labper) – 협동로봇을 이용한 시약 배합 자동화 시스템
 
> **조 이름:** D-2
 
| 팀원 (GitHub) | 주요 담당 업무 |
|:---:|:---|
| [임승우](https://github.com/WooSeung00) | 프로젝트 관리(PM), 충돌 정지 후 복구, 용기 누락 처리, 혼합통 전달 초기 구현 및 검증 ([개발 기록](./docs/임승우_개발기록.md)) |
| [김선우](https://github.com/kswoo02) | 그리퍼 제어, 뚜껑 열기·누르기·닫기, 컵 잡기 및 붓기, 좌표 설정과 경로 계획, 제어 알고리즘 개발, 공정 시간 단축 ([개발 기록](./docs/김선우_개발기록.md)) |
| [이성진](https://github.com/LeeSeongJinn) | 재료 혼합, 혼합통 전달 동작 수정, 예비 통 배치 기능 개발, 작업대 청소 로직, 고정 좌표 티칭 ([개발 기록](./docs/이성진_개발기록.md)) |
| [최충만](https://github.com/tastestar91) | 프론트엔드 및 백엔드 개발, 데이터베이스 구축, 제어 알고리즘 개발 ([개발 기록](./docs/최충만_개발기록.md)) |
 
전체 공정 통합은 팀원 네 명이 함께 진행했습니다.
 
랩퍼(Lab + Helper)는 두산 M0609 협동로봇으로 실험실의 시약 배합 과정을 자동화하는 시스템입니다. 시연에서는 시약 대신 색 자갈을 사용합니다.
 
작업자는 웹 화면이나 HMI(작업자용 제어 화면)에서 A·B·C 중 두 컵을 선택하고 컵별 목표량을 **50~150 g**으로 설정합니다. 로봇은 두 재료를 혼합통에 차례로 붓고 뚜껑을 닫아 흔들어 섞습니다. 혼합통을 작업자에게 건넨 뒤에는 다음 작업에 쓸 빈 통을 받침에 놓습니다.

### 🎬 시연 영상 (60초)

https://github.com/user-attachments/assets/83fc763d-bd88-470f-832c-96b21d567849

* *실제 로봇으로 용기 확인부터 정량 투입, 혼합, 작업자 전달, 예비 통 배치, 작업대 청소까지 진행한 장면입니다(구간별 배속).*
 
## 1. 🎨 시스템 설계 및 플로우 차트
 
### 1-1. 시스템 설계도 (System Architecture)
 
<p align="center">
  <img src="./images/system_design.png" alt="두 PC 사이의 ROS 2 통신과 협동로봇 및 그리퍼 제어 구조" width="820">
</p>
 
* *설명: 관제 PC는 작업 요청과 기록 수집을 담당하고, 로봇 제어 PC는 로봇 팔과 그리퍼를 제어합니다.*
 
웹 서버와 HMI는 ROS 2 토픽 `/labper/cmd`로 명령을 보내고 `/labper/runner`로 진행 상태를 받습니다. 로봇 제어 PC의 `web_runner`가 `full_fast`를 실행하면 `dsr_controller2`를 통해 로봇 팔이 움직입니다. 공정 프로그램은 Modbus TCP로 RG2 그리퍼를 직접 제어합니다.
 
### 1-2. 플로우 차트 (Flow Chart)
 
<p align="center">
  <img src="./images/flow_chart.png" alt="컵과 혼합통 확인, 컵별 반복 투입, 혼합, 작업자 전달 및 예비 통 배치 순서" width="700">
</p>
 
* *설명: 로봇은 선택한 두 컵과 혼합통이 제자리에 있는지 확인한 뒤 뚜껑을 열고, 컵마다 투입량을 추정하면서 기울이는 각도를 조절합니다.*
 
로봇은 컵을 기울이기 전에 손목 관절 J4의 토크로 컵의 무게를 추정합니다. 재료를 부을 때는 J4와 J5의 토크 변화로 누적 투입량을 추정합니다. 예를 들어 목표량이 100 g이면 추정량이 95 g 이상일 때 붓기를 멈춥니다. **5 g은 정지 기준이며, 실제 투입 오차는 이보다 클 수 있습니다.** 전자저울로 잰 실제 오차는 [6. 측정 결과](#6--측정-결과-measurement-results)에 정리했습니다.
 
재료가 부족하거나 한 컵의 투입을 완료하지 못하면 남은 재료를 붓지 않고 혼합 공정을 중단합니다. 작업대 청소는 웹 화면의 **바닥 닦기** 버튼으로 별도로 실행합니다.
 
**가상 로봇 시연** · [웹 화면(GIF)](./docs/gifs/frontend_virtual_run.gif) · [HMI(GIF)](./docs/gifs/hmi_virtual_run.gif)
 
---
 
## 2. 🖥️ 운영체제 환경 (OS Environment)
 
* **OS:** Ubuntu 24.04 LTS (로봇 제어 PC 및 관제 PC)
* **ROS Version:** ROS 2 Jazzy
* **Language:** Python 3 (로봇 제어, 웹 서버, HMI), JavaScript (웹 화면)
* **IDE:** VS Code
 
---
 
## 3. 🛠️ 사용 장비 목록 (Hardware List)
 
| 장비명 (Model) | 수량 | 비고 |
|:---:|:---:|:---|
| 두산 M0609 | 1대 | 6축 협동로봇, 가반하중 6 kg, 작업 반경 900 mm |
| OnRobot RG2 | 1대 | 전동 그리퍼, 가반하중 2 kg, 최대 개방 폭 110 mm |
| 로봇 제어 PC | 1대 | 로봇 드라이버 및 공정 실행 |
| 관제 PC | 1대 | 웹 서버, HMI 및 기록 수집기 실행 |
| 재료 컵(A·B·C) | 3개 | 높이 95 mm, 입구 외경 78 mm, 빈 컵 무게 18 g |
| 혼합통 | 2개 | 나사식 뚜껑이 있는 작업용 통 1개와 예비 통 1개 |
| 용기 받침 | — | 컵과 혼합통 고정용. 예비 통은 높이 20 mm의 받침에 배치 |
| 전자저울 | 1대 | 로봇이 추정한 투입량을 검증할 때 사용 |
| 걸레 | 1개 | 작업대 청소용 |
 
---
 
## 4. 📦 의존성 (Dependencies)
 
* **공통** — ROS 2 Jazzy, `colcon`, Fast DDS Discovery Server, 두산 및 OnRobot ROS 2 패키지(`ws_dsr/src`에 포함)
* **로봇 제어 PC** — `labper`, `m0609_rg2_bringup`, NumPy, `pymodbus==3.6.9`
* **관제 PC** — FastAPI, WebSocket을 지원하는 Uvicorn(`uvicorn[standard]`), Three.js(`frontend/vendor/three`에 포함)
* **선택 기능** — PyQt5(HMI), Matplotlib(청소 경로 시각화), Node.js와 PM2(프로세스 관리)
* **기록 저장 및 백업** — PostgreSQL 연동 시 `psycopg2-binary` 또는 `psycopg`, MinIO 백업 시 MinIO Client(`mcli`)
 
Python 패키지를 `requirements.txt` 형식으로 정리하면 다음과 같습니다. 버전은 저장소 문서에 적힌 것만 고정했습니다.
 
```text
# 로봇 제어 PC
numpy<2
pymodbus==3.6.9        # RG2 그리퍼 Modbus TCP 제어
 
# 관제 PC
fastapi
uvicorn[standard]
 
# 선택 기능
PyQt5                  # HMI
matplotlib             # 청소 경로 시각화
psycopg2-binary        # PostgreSQL 기록 저장 (또는 psycopg)
```
 
드라이버 설치와 빌드에 필요한 패키지는 [워크스페이스 설치 안내](./ws_dsr/src/README.md)에서 확인할 수 있습니다.
 
---
 
## 5. ▶️ 실행 순서 (Usage Guide)
 
아래 명령은 두 PC에 프로젝트가 설치되어 있고 Fast DDS Discovery Server가 실행 중인 환경을 기준으로 합니다. 각 터미널은 저장소를 받은 최상위 폴더(예: `Labper`)에서 시작합니다.
 
> **실제 로봇 사용 시 주의**<br>
> 웹 서버는 연결 과정에서 로봇의 운전 모드를 전환합니다. 로봇이 정지한 상태에서 서버를 시작하고, 작업 공간과 물리적 비상정지 버튼을 확인한 뒤 실행하세요. 웹과 HMI에서 작업을 시작하면 로봇이 즉시 움직일 수 있습니다.
 
### Step 1. [두 PC] ROS 2 환경 설정 및 드라이버 빌드
 
두 PC에서 각각 `ws_dsr`를 빌드합니다. 최초 설치 후에는 패키지가 변경될 때만 다시 빌드합니다.
 
```bash
source /opt/ros/jazzy/setup.bash
(cd ws_dsr && colcon build)
```
 
이후 **새 터미널을 열 때마다** 아래 환경 설정을 적용합니다. 아래 값은 [프로젝트의 기본 설정](./labper/src/labper/launch/labper.launch.py)입니다. 두 PC에서 같은 도메인 ID와 디스커버리 서버를 사용하세요.
 
```bash
source /opt/ros/jazzy/setup.bash
source ws_dsr/install/setup.bash
export ROS_DOMAIN_ID=60
export ROS_DISCOVERY_SERVER=';;172.24.3.49:11811'
unset ROS_SUPER_CLIENT
```
 
### Step 2. [로봇 제어 PC · 터미널 1] 로봇과 그리퍼 연결
 
로봇 전원을 켜고 컨트롤러에 툴 `Tool Weight`와 TCP `GripperDA_v1`이 등록되어 있는지 확인합니다. 프로젝트의 기본 연결 주소는 로봇이 `192.168.1.100`, RG2 컴퓨트 박스가 `192.168.1.1`입니다.
 
```bash
ros2 launch m0609_rg2_bringup bringup.launch.py mode:=real host:=192.168.1.100
```
 
### Step 3. [로봇 제어 PC · 터미널 2] 공정 실행 노드 시작
 
터미널 1을 열어 둔 채 새 터미널에서 Step 1의 환경 설정을 적용합니다. `labper`를 빌드하고 웹과 HMI의 명령을 받는 `web_runner`를 시작합니다.
 
```bash
(cd labper && colcon build)
source labper/install/setup.bash
ros2 launch labper labper.launch.py discovery:="$ROS_DISCOVERY_SERVER"
```
 
### Step 4. [관제 PC] 웹 서버 실행
 
Step 1의 환경 설정을 적용한 터미널에서 웹 서버를 실행합니다. 서버가 웹 화면도 함께 제공합니다.
 
```bash
bash backend/run_backend.sh
```
 
### Step 5. [관제 PC] HMI 및 기록 수집기 실행 (선택)
 
필요한 프로그램을 각각 별도 터미널에서 실행합니다. Step 1의 환경 설정을 적용하고, 첫 작업부터 기록하려면 혼합을 시작하기 전에 수집기를 실행합니다.
 
```bash
# HMI에서 작업 진행 상황과 알람 확인
python3 hmi/main.py
```
 
```bash
# 작업 중 관절값을 backend/data/runs/에 저장
bash backend/run_collector.sh
```
 
### Step 6. [관제 PC] 혼합 작업 시작
 
> **예비 통 배치 시 주의**<br>
> 웹 시작 확인창에는 작업자가 빈 통을 로봇에 건네라는 이전 안내가 남아 있습니다. 현재 [제어 프로그램](./labper/src/labper/labper/handback.py)은 지정된 받침에서 예비 통을 직접 집습니다. 빈 통을 그리퍼에 손으로 넣지 마세요.
 
1. 재료 컵 두 개와 뚜껑을 닫은 혼합통을 제자리에 놓습니다. 예비 통은 높이 20 mm의 받침에 세워 둡니다.
2. 관제 PC에서 [웹 화면](http://127.0.0.1:8000)을 열고 **준비 완료** 상태를 확인합니다. 다른 PC에서는 `http://<관제 PC IP>:8000`으로 접속합니다.
3. 컵 두 개와 각 컵의 목표량을 지정하고 **혼합 시작**을 누릅니다.
4. 용기가 없다는 안내가 나오면 용기를 제자리에 놓고 손을 뺀 뒤 **컵 넣음, 다시 확인**을 누릅니다. 로봇은 비어 있던 위치만 다시 확인합니다.
5. **지금 잡고 들어 올리세요**라는 안내가 나오면 혼합통을 받아 물러납니다. 로봇이 예비 통을 혼합통 자리에 놓으면 작업이 끝납니다.
 
<details>
<summary>PM2로 웹 서버와 수집기 관리하기</summary>
 
Step 4와 Step 5의 웹 서버 및 수집기 명령을 아래 명령으로 대체할 수 있습니다. 이미 실행 중인 프로세스와 중복으로 시작하지 마세요. 전체 설정에는 MinIO 서버도 포함되므로 여기서는 두 프로세스만 선택합니다.
 
```bash
pm2 start ecosystem.config.js --only rd2-backend,rd2-collector
pm2 save
```
 
</details>
 
<details>
<summary>로봇 제어 PC의 터미널에서 직접 실행하기</summary>
 
Step 2의 드라이버를 실행한 상태에서 Step 3의 `web_runner` 대신 아래 명령 중 하나를 실행합니다. `ws_dsr`와 `labper`의 환경 설정을 모두 적용한 터미널을 사용합니다.
 
```bash
# A와 C에서 각각 50 g씩 투입하고 혼합통 전달 및 예비 통 배치까지 실행
ros2 run labper full_test part=open,pour,lid,shake,hand a=50 c=50
 
# 작업대 청소만 실행
ros2 run labper full_test part=wipe
```
 
`full_test`에서 `part`를 생략하면 혼합 후 작업대 청소 단계까지 포함됩니다. 터미널에서는 한두 컵을 선택하고 컵당 10~150 g을 지정할 수 있습니다.
 
</details>
 
<details>
<summary>프로젝트 폴더 및 관련 문서</summary>
 
| 폴더 | 내용 |
|---|---|
| [labper/src/labper](./labper/src/labper) | 로봇 동작 제어, 공정 실행 및 ROS 2 실행 설정 |
| [ws_dsr](./ws_dsr) | 두산 로봇과 RG2 그리퍼 드라이버 |
| [backend](./backend) · [frontend](./frontend) | FastAPI 웹 서버, 기록 수집기 및 Three.js 기반 3D 화면 |
| [hmi](./hmi) | PyQt5 기반 작업 제어 및 모니터링 화면 |
| [docs](./docs) | 측정 결과, 문제 해결 기록 및 시연 영상 |
 
* [문제와 해결 과정](./docs/2026-12-18-problems-and-solutions.md) · [관련 시험 기록](./docs/2026-12-18-problems-and-solutions-logs.md)
* [관절 토크를 이용한 무게 추정](./docs/2026-12-18-weight-measure-overview.md)
* [목표 투입량에 따른 컵 기울기 조절](./docs/2026-12-18-cup-pour-angle.md)
* [제어기 내장 무게 측정 기능과 관절 토크 방식 비교](./docs/2026-12-18-workpiece-weight.md)
* [실행 기록 분석: 성공률 · 실패 원인 · 공정별 시간](./docs/2026-12-18-run-statistics.md)
* [컵 무게·투입량 측정 개선 기록](./docs/2026-12-17-cup-weight-improvement.md)
 
</details>
 
---
 
## 6. 📊 측정 결과 (Measurement Results)
 
모든 수치는 **실제 로봇**과 **전자저울**로 잰 값이며, 저장소의 기록 파일에서 다시 계산할 수 있습니다. 시연 재료는 색 자갈입니다.
 
* **원본 데이터:** [`backend/data/pour.db`](./backend/data/pour.db)의 `cup_pours` 테이블(붓기 1회당 1행, 같은 내용이 [`labper/logs/cup_pour6.csv`](./labper/logs/cup_pour6.csv)에도 있음)
* **집계 기간:** 2026-12-16 19:20 ~ 2026-12-18 (측정 직전 1 cm 하강 동작인 dip을 적용한 뒤의 기록)
* 저울 값에는 받는 혼합통 무게 80 g이 들어 있어, 투입량은 `저울 값 − 80 g`으로 계산했습니다.
 
### 6-1. 로봇이 추정한 투입량 vs 저울 (측정 오차)
 
로봇이 관절 토크로 추정한 누적 투입량에서 저울로 잰 실제 투입량을 뺀 값입니다.
 
| 측정 방식 | 비교 수 | 평균 | 표준편차 | RMSE | ±5 g 이내 | 범위 |
|:---|---:|---:|---:|---:|---:|---:|
| dip 적용 전 (~12-16 19:18) | 51 | +2.4 g | – | 9.2 g | 59 % | 최대 차이 38.3 g |
| **dip 적용 후 (현재 방식)** | **209 (87회 실행)** | **+1.1 g** | **3.5 g** | **3.7 g** | **85 %** | **−8.6 ~ +13.7 g** |
 
* 측정 직전에 컵을 10 mm 올렸다가 10 mm/s로 내려와 멈추도록 해, 관절 마찰이 걸리는 방향을 매번 같게 만들었습니다. 붓지 않고 반복 측정했을 때의 흔들림이 −8~+11 g에서 3.7 g 이내로 줄었습니다.
* 집계 조건: 20 g 이상 부은 붓기, 컵 미끄러짐이나 안전장치로 멈춘 붓기 제외, 저울과 30 g 넘게 차이 나는 짝 제외(dip 적용 후에는 해당 없음).
* dip 적용 전 행은 [컵 무게·투입량 개선 기록](./docs/2026-12-17-cup-weight-improvement.md)과 같은 기준으로 계산한 값입니다.
* 실행마다 지금까지의 저울 기록으로 환산식을 다시 맞춥니다. 12-18 기준 식으로 338쌍을 다시 계산하면 RMSE 3.4 g입니다(실행 하나를 빼고 맞추면 3.5 g). [무게 측정 정리](./docs/2026-12-18-weight-measure-overview.md)
 
### 6-2. 최종 투입량 vs 목표량 (투입 오차)
 
컵 하나의 붓기를 마쳤을 때 저울로 잰 투입량에서 목표량을 뺀 값입니다.
 
| 붓기를 멈춘 판단 기준 | 컵 수 | 평균 | 표준편차 | RMSE | ±5 g 이내 | 범위 |
|:---|---:|---:|---:|---:|---:|---:|
| 저울 값 (저울 비교 시험) | 75 | +0.9 g | 5.5 g | 5.6 g | 79 % | −24 ~ +15 g |
| **로봇 추정값 (저울 없이 판단)** | **6** | **+0.8 g** | **4.8 g** | **4.9 g** | **83 %** | **−5 ~ +10 g** |
 
* 로봇이 스스로 멈춘 6컵의 오차는 −5, −3, 0, 0, +3, +10 g입니다. 표본이 적어 추가 시험이 필요합니다.
* 저울 비교 시험은 저울 값으로 멈출지 정했기 때문에 저울 없이 운전할 때의 결과와 같지 않습니다. 이 행은 각도 조절(얼마나 기울일지)의 정확도를 보여 줍니다.
* 붓기 도중 컵이 미끄러지거나 안전장치로 멈춘 컵은 제외했습니다. 찌그러진 B 컵으로 한 12-17 저녁 실행 일부가 여기에 해당합니다.
* 
### 6-3. 남은 오차 원인
 
* **실행마다 추정값이 통째로 ±5~6 g 밀림:** 같은 실행 안의 값은 함께 움직입니다. 쉬었다가 다시 시작할 때 빈손 기준 J4 토크가 바뀌는 것으로 보아 관절 온도 영향으로 추정하지만 아직 측정하지 않았습니다.
* **자갈이 입구에 걸렸다 한꺼번에 쏟아짐:** 남은 양이 10 g 미만일 때 12~14 g이 나온 적이 있습니다. 넘친 양은 되돌릴 수 없어 측정보다 큰 오차 원인입니다.
* **정지 기준 5 g:** 목표보다 최대 5 g 적게 멈출 수 있어, 두 컵을 부으면 합계가 최대 10 g 모자랄 수 있습니다.
 
### 6-4. 무게 측정 방식 비교
 
| 방식 | 저울과의 차이 | 결정 |
|:---|:---|:---|
| 툴 힘 Fz (`get_tool_force`) | A 자리에서 실제의 1.43배, B 자리 0.98배로 자세에 따라 달라짐 | 사용 안 함 |
| 컨트롤러 workpiece 무게 (`get_workpiece_weight`) | 투입량을 항상 7~18 g 많게 읽음 (4회) | 사용 안 함 |
| 컵 무게: 들자마자 J2 토크 | RMSE 15.3 g, ±5 g 이내 20 % (35회) | 사용 안 함 |
| **컵 무게: 손목 J4 토크 차이** | **RMSE 6.8 g, ±5 g 이내 74 % (35회)** | **사용** |
| **투입량: 손목 J4 + J5 토크 변화** | **RMSE 3.7 g (6-1 참고)** | **사용** |
 
출처: [무게 측정 정리](./docs/2026-12-18-weight-measure-overview.md) · [컵 무게·투입량 개선](./docs/2026-12-17-cup-weight-improvement.md) · [workpiece 비교](./docs/2026-12-18-workpiece-weight.md) · [A·B 자리 무게 차이](./docs/2026-12-15-lift-weight-A-vs-B.md)
 
### 6-5. 공정 실행 결과
 
| 항목 | 결과 | 기록 파일 |
|:---|:---|:---|
| 전체 공정 (실제 로봇) | 207회 중 완료 135 · 오류 39 · 사용자 중단 33, **완료율 78 %** (중단 제외 135/174) | [`full_runs.csv`](./labper/logs/full_runs.csv) |
| 완료한 실행의 전체 시간 | 중앙값 196 s (최소 80 s, 최대 1,274 s) | [`full_runs.csv`](./labper/logs/full_runs.csv) |
| 통합 실행 시간 단축 | 12-15 1,094·1,150 s → 12-16 653·655 s (평균 약 42 % 단축) | [통합 실행 기록](./docs/2026-12-18-problems-and-solutions-logs.md) |
| 뚜껑 닫기 | 46회 중 완료 39 · 오류 2 · 중단 5 | [`lid_runs.csv`](./labper/logs/lid_runs.csv) |
| 섞기 | 33회 중 완료 29 · 오류 3 · 중단 1 | [`shake_runs.csv`](./labper/logs/shake_runs.csv) |
| 혼합통 건네기 | 19회 모두 완료 | [`handover_runs.csv`](./labper/logs/handover_runs.csv) |
| 작업대 닦기 | 26회 중 완료 16 · 오류 9 · 중단 1 | [`wipe_runs.csv`](./labper/logs/wipe_runs.csv) |
 
* 오류 39건 중 16건은 컵 움직임, 컵 무게 범위 초과, 접촉 힘 이상을 감지한 안전장치가 일부러 멈춘 경우입니다. 그리퍼 안전회로 잠김, 컨트롤러 무응답 같은 장비 문제는 9건입니다.
* 시험하며 조건과 코드를 계속 바꾼 기록이므로, 완료율은 같은 조건에서의 성공 확률이 아닙니다. [실행 기록 분석](./docs/2026-12-18-run-statistics.md)
 
<details>
<summary>측정 오차·투입 오차 다시 계산하기</summary>
 
저장소 최상위 폴더에서 실행합니다. 기록이 늘면 결과도 달라집니다.
 
```bash
python3 - <<'PY'
import sqlite3, statistics as st
db = sqlite3.connect("file:backend/data/pour.db?mode=ro", uri=True)
 
def show(name, e):
    rms = (sum(x * x for x in e) / len(e)) ** 0.5
    print(f"{name}: {len(e)}개, 평균 {st.mean(e):+.1f} g, 표준편차 {st.pstdev(e):.1f} g, "
          f"RMSE {rms:.1f} g, ±5 g 안 {sum(abs(x) <= 5 for x in e) / len(e):.0%}, "
          f"범위 {min(e):+.1f} ~ {max(e):+.1f} g")
 
# 측정 오차: 로봇 추정 누적량 - 저울 (dip 적용 후, 실제 로봇, 20 g 이상 부은 붓기)
e = [r[0] for r in db.execute("""
    SELECT robot_g - (scale_g - 80) FROM cup_pours
    WHERE real = 1 AND method <> 'dip 없음' AND robot_g IS NOT NULL AND scale_g >= 100
      AND coalesce(slip, 0) = 0 AND coalesce(guard, 0) = 0""")]
show("측정 오차", [x for x in e if abs(x) <= 30])
 
# 투입 오차: 컵마다 마지막 붓기의 저울 값 - 목표 (미끄러짐·안전장치 정지 컵 제외)
cups = {}
for run, site, goal, scale, judge, slip, guard in db.execute("""
    SELECT run_id, site, goal_g, scale_g, judge, slip, guard FROM cup_pours
    WHERE real = 1 AND method <> 'dip 없음' ORDER BY run_id, site, step"""):
    c = cups.setdefault((run, site), {"bad": False})
    c["bad"] |= bool(slip) or bool(guard)
    c.update(goal=goal, scale=scale, judge=judge)
for judge in ("저울", "로봇"):
    show(f"투입 오차 (멈춤 판단: {judge})",
         [c["scale"] - 80 - c["goal"] for c in cups.values()
          if not c["bad"] and c["scale"] is not None and c["judge"] == judge])
PY
```
 
</details>
