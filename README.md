# 랩퍼 (Labper = Lab + Helper)
> **조 이름:** D-2
> **팀원:** 임승우_김선우_이성진_최충만

협동로봇 한 대가 실험실의 시약 배합을 대신합니다.
작업자가 웹에서 A·B·C 세 컵 중 두 개와 컵별 목표량(50~150 g)을 고르면, 두산 M0609가 아래 일을 차례로 합니다.

1. 혼합통 뚜껑을 엽니다.
2. 두 재료를 목표량만큼 나눠 붓습니다.
3. 뚜껑을 닫고 섞습니다.
4. 작업자에게 건넵니다.
5. 다음 작업에 쓸 빈 통을 받침에 꽂습니다.

시연은 시약 대신 색 자갈로 합니다. 부은 양은 저울 없이 **손목 관절(J4·J5) 토크로 추정**하고, 목표까지 5 g 이하가 남으면 붓기를 멈춥니다.

<p align="center">
  <img src="./docs/gifs/frontend_virtual_run.gif" alt="웹 화면에서 혼합 작업을 실행하는 모습 (가상 로봇)" width="700">
</p>

---

## 1. 🎨 시스템 설계 및 플로우 차트

### 1-1. 시스템 설계도 (System Architecture)

```mermaid
graph LR
  subgraph CTRL["관제 PC"]
    BE["labper_stop<br/>웹 backend (FastAPI)"]
    HMI["hmi_worker<br/>HMI (PyQt5)"]
    REC["labper_run_listener · record_listener<br/>수집기"]
  end
  subgraph ROBOT["로봇 PC"]
    WR["labper_web_runner"]
    FT["/dsr01/full_test<br/>통합 공정"]
    DRV["dsr_controller2<br/>로봇 드라이버"]
  end
  BR["웹 브라우저"] -- "WebSocket" --> BE
  BE -- "/labper/cmd" --> WR
  HMI -- "/labper/cmd" --> WR
  WR -- "/labper/runner" --> BE
  WR -- "/labper/runner" --> HMI
  WR -- "full_fast" --> FT
  FT -- "/labper/run · /labper/record" --> REC
  FT -- "/labper/run · /labper/record" --> HMI
  FT -- "이동·힘 서비스" --> DRV
  DRV --> ARM["M0609"]
  FT -- "Modbus TCP" --> RG2["OnRobot RG2"]
  DRV -- "/dsr01/joint_states" --> BE
  DRV -- "/dsr01/joint_states" --> REC
  REC --> DB[("PostgreSQL · MinIO")]
```

* 관제 PC는 작업 요청과 화면 표시를 맡고, 로봇 PC는 실제 동작을 실행합니다. 두 PC는 같은 ROS 2 Discovery Server로 서로를 찾습니다.
* 로봇팔은 `dsr_controller2` 서비스로 움직입니다. RG2 그리퍼는 ROS를 거치지 않고 Modbus TCP로 직접 제어합니다.
* 비상정지는 `labper_stop` 노드가 따로 처리합니다. 그래서 로봇이 응답을 기다리는 동안에도 정지 명령을 보낼 수 있습니다.
* 웹·HMI·터미널 어디에서 시작한 실행이든 웹 화면이 같은 진행 상태를 따라가 보여 줍니다.

### 1-2. 플로우 차트 (Flow Chart)

```mermaid
graph TD
  A["1 컵·목표량 선택<br/>세 컵 중 두 개"] --> B{"컵·혼합통 있음?"}
  B -- 아니요 --> W["대기 · 보충 후 '다시 확인'"] --> B
  B -- 예 --> C["2 뚜껑 열기 · (2,3)에 보관"]
  C --> D["3 컵 잡기 · 손목 토크로 무게 측정"]
  D --> E{"자갈 충분?"}
  E -- 예 --> F["4 기울여 붓기 · 토크로 누적량 추정"]
  F --> G{"목표까지 5 g 넘게 남음?"}
  G -- 예 --> F
  G -- 아니요 --> H["5 컵 제자리"]
  E -- 아니요 --> H
  H --> I{"남은 컵 있음?"}
  I -- "예 (다음 컵)" --> D
  I -- "앞 컵 실패" --> X["투입 중단 · 남은 컵 붓지 않음"]
  I -- "아니요 (다 부음)" --> J["6 뚜껑 닫기·섞기 · 토크와 높이로 잠금 확인"]
  J --> K["7 사람에게 전달 · 받쳐 드는 힘 3 N 감지"]
  K --> L["8 빈 통 꽂기 · 고정 자리의 빈 통을 받침에"]
  S["'바닥 닦기' 버튼 (따로 실행)"] --> T["홈 이동 → 작업대 닦기 → 걸레 제자리"]
  style W fill:#fff0cd,color:#704200
  style X fill:#fff0cd,color:#704200
```

* 웹의 '혼합 시작'과 HMI의 시작은 열기 → 붓기 → 닫기 → 섞기 → 전달·빈 통 꽂기를 한 번에 실행하고, 사람에게 건네면 끝납니다. 작업대 청소는 '바닥 닦기' 버튼으로 따로 실행합니다.
* 충돌로 멈추면(청소 중 포함) 작업자가 주변을 확인한 뒤 '복구하고 이어서'를 눌러 멈춘 동작부터 다시 합니다.
* 시작 전 컵 확인은 기본으로 켜져 있고, 터미널에서는 `nocup` 으로 끌 수 있습니다.

---

## 2. 🖥️ 운영체제 환경 (OS Environment)
이 프로젝트는 다음 환경에서 개발하였습니다.

* **OS:** Ubuntu 24.04 LTS (로봇 PC, 관제 PC)
* **ROS Version:** ROS 2 Jazzy
* **Language:** Python 3 (로봇·backend·HMI), JavaScript (웹 화면, Three.js)
* **IDE:** VS Code

---

## 3. 🛠️ 사용 장비 목록 (Hardware List)
프로젝트에 사용된 주요 하드웨어 장비입니다.

| 장비명 (Model) | 수량 | 비고 |
|:---:|:---:|:---|
| 두산 M0609 | 1 | 6축 협동로봇, 가반하중 6 kg, 작업 반경 900 mm |
| OnRobot RG2 | 1 | 그리퍼, 가반하중 2 kg, 최대 폭 110 mm |
| 로봇 제어 PC | 1 | 로봇 드라이버, 통합 공정 실행 |
| 관제 PC | 1 | 웹 서버, HMI, 기록 수집기 |
| 재료 컵 (A·B·C) | 3 | 플라스틱 컵, 높이 95 mm, 입구 외경 78 mm, 18 g |
| 혼합통 | 2 | 나사식 뚜껑. 1개는 작업용, 1개는 예비 통 (높이 20 mm 받침 위에 둠) |
| 용기 받침 | - | 컵과 혼합통 고정용 |
| 전자저울 | 1 | 로봇이 추정한 무게를 검증할 때만 사용 |
| 걸레 | 1 | 작업대 청소용 |

---

## 4. 📦 의존성 (Dependencies)
프로젝트 실행에 필요한 라이브러리입니다.

**ROS 2 패키지** (`ws_dsr` 워크스페이스에 포함)
* doosan-robot2 (`dsr_controller2`, `dsr_msgs2`, `DSR_ROBOT2`)
* onrobot-ros2 (`onrobot_rg_control`, `onrobot_rg_msgs`)
* `m0609_rg2_bringup` (M0609 + RG2 브링업)

**Python**
* numpy
* matplotlib
* PyQt5 (HMI)
* fastapi, uvicorn (웹 backend)
* psycopg2-binary (PostgreSQL 기록 저장, 없으면 저장만 꺼짐)

**기타**
* Node.js + pm2 (관제 PC의 웹 서버·수집기 상시 실행)
* PostgreSQL, MinIO (실행 기록 저장, 선택)
* Three.js (웹 3D 화면, `frontend/vendor` 에 포함)

---

## 5. ▶️ 실행 순서 (Usage Guide)
프로젝트를 실행하기 위한 순서입니다. 두 PC 모두 같은 `ROS_DOMAIN_ID`(기본 60)와 `ROS_DISCOVERY_SERVER` 를 써야 합니다.

### Step 1. [로봇 PC] 로봇 연결
로봇 전원을 켜고 드라이버와 그리퍼를 연결합니다.
```bash
cd ws_dsr && colcon build && source install/setup.bash
ros2 launch m0609_rg2_bringup bringup.launch.py mode:=real host:=192.168.1.100
```

### Step 2. [로봇 PC] 공정 패키지 빌드 및 실행 노드 켜기
웹·HMI에서 보낸 시작·정지 명령을 받는 `web_runner` 를 띄웁니다. 켜 두면 웹에서 로봇을 움직일 수 있으므로, 비상정지 버튼 옆에 사람이 있을 때만 켭니다.
```bash
cd labper && colcon build && source install/setup.bash
ros2 launch labper labper.launch.py
```

### Step 3. [관제 PC] 웹 서버와 수집기 실행
웹 backend가 화면(`frontend/`)까지 함께 띄웁니다.
```bash
pm2 start ecosystem.config.js && pm2 save
```
브라우저에서 `http://<관제 PC IP>:8000` 에 접속합니다. 부을 컵 두 개와 목표량을 고른 뒤 '혼합 시작'을 누릅니다.

### Step 4. [관제 PC] HMI 실행 (선택)
진행률, 알람, 실행 기록, 투입 오차 분석을 봅니다.
```bash
python3 hmi/main.py
```

### (참고) 터미널에서 직접 실행
웹 없이 로봇 PC에서 바로 실행할 수도 있습니다.
```bash
ros2 run labper full_test a=50 c=50          # A 50 g, C 50 g 으로 전체 공정
ros2 run labper full_test part=wipe          # 작업대 청소만
```

---

## 📁 폴더 구성

| 폴더 | 내용 |
|---|---|
| `labper/src/labper` | 로봇 동작: 뚜껑 열기·닫기, 붓기, 섞기, 건네기, 빈 통 꽂기, 청소, 통합 실행 |
| `labper` | 실행·작업 기록 (`work.log`, `logs/`, `lid_open_troubles.md`) |
| `backend`, `frontend` | 웹 서버(FastAPI)와 웹 화면(Three.js 3D) |
| `hmi` | 관제 화면 (PyQt5) |
| `ws_dsr` | 두산 로봇·RG2 드라이버 워크스페이스 |
| `docs` | 측정·개선 기록, 문제·해결 정리, DB 접속 방법, 시연 GIF |

### 📄 주요 문서
* [문제와 해결 정리](./docs/2026-12-18-problems-and-solutions.md) — 기능별 오류 → 해결 (근거 기록: [logs](./docs/2026-12-18-problems-and-solutions-logs.md))
* [무게 재기 기술 정리](./docs/2026-12-18-weight-measure-overview.md) — 손목 토크로 컵 무게·부은 양을 재는 방법
* [컵 붓기 각도](./docs/2026-12-18-cup-pour-angle.md) — 붓는 각도를 정하는 방법과 결과
* [제어기 내장 무게 비교](./docs/2026-12-18-workpiece-weight.md) — 쓰지 않은 이유
