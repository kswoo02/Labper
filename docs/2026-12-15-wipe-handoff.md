# 바닥 닦기(걸레질) 인수인계 — 2026-12-15

다음 작업자(또는 새 Claude 세션)가 바로 이어서 할 수 있게 정리한 문서. 자세한 과정은 `labper/work.log` 의 2026-12-15 줄들과 `labper/lid_open_troubles.md` 끝부분에 있다.

## 1. 지금 상태 한 줄 요약
- 실제 로봇에서 `wipe_move m13=50` 이 **처음부터 끝까지 완료됨** (실행ID `20261215_155242`: 걸레 집기 → 묶음 2 개, 줄 28 개 문지르기 → 걸레 제자리 → 시작 자세).
- 코드는 `labper` 패키지에 있고 **커밋 안 함** (git 에 추적 안 된 파일·수정 상태).

## 2. 파일 위치 (원격 main `f56f00f` 기준 구조)
| 무엇 | 경로 |
|---|---|
| 걸레질 프로그램 | `labper/src/labper/labper/wipe_move.py` |
| RViz 시각화 (책상·병·걸레·충돌 감시) | `labper/src/labper/labper/wipe_viz.py` |
| RViz 설정 | `labper/src/labper/rviz/wipe.rviz` |
| 실행 이름 등록 | `labper/src/labper/setup.py` (`wipe_move`, `wipe_viz`, rviz 설치 줄 추가) |
| 기록 csv·경로 그림 | `labper/logs/` (`wipe_runs.csv`, `wipe_steps.csv`, `wipe_move.csv`, `wipe_plan.png`) — `.gitignore` 대상 |
| 작업 기록 | `labper/work.log`, `labper/lid_open_troubles.md` |

- `pour_move.LOG_DIR` 은 원격 코드에서 `~/ws_cobot_pjt/R_D2/labper/logs` 로 고정. 이 PC 는 저장소가 `~/R_D2` 라서 그 경로를 `~/R_D2/labper/logs` 로 가는 **심볼릭 링크**로 만들어 둠.
- 예전 `ws_dsr/src/rokey` 는 원격에서 없어졌다 (labper 로 합쳐짐). 예전 `labter/` 도 `labper/` 로 이름이 바뀜.

## 3. 실행 방법
이 PC 에서는 브링업과 프로그램 터미널 **모두** 아래 설정을 먼저 한다 (이유는 6 절).
```bash
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=60
```
터미널 1 (브링업):
```bash
ros2 daemon stop
ros2 launch m0609_rg2_bringup bringup.launch.py mode:=real host:=192.168.1.100 port:=12345 model:=m0609
```
- 로그에 `Configured and activated dsr_controller2` 가 나와야 정상.

터미널 2 (걸레질):
```bash
source ~/R_D2/labper/install/setup.bash
ros2 run labper wipe_move plan m13=50   # 로봇 없이 경로만, labper/logs/wipe_plan.png
ros2 run labper wipe_move check         # 움직이지 않고 ikin 표
ros2 run labper wipe_move grab          # 걸레 집기만 (집고 50 mm 들기 -> Enter -> 놓기)
ros2 run labper wipe_move dry m13=50    # 걸레 없이 바닥 30 mm 위로 같은 길
ros2 run labper wipe_move m13=50        # 집고 닦기 (묶음마다 Enter), auto 를 붙이면 Enter 없이
ros2 run labper wipe_viz m13=50         # RViz (가상 로봇과 같이 쓰면 걸레가 손끝을 따라감)
```
- 빌드: `cd ~/R_D2/labper && colcon build --symlink-install` (symlink 빌드라 .py 수정은 다시 빌드 안 해도 됨).
- 옵션: `press=10`(N) `pitch=60` `clear=45` `edge=15` `vel=70`(mm/s) `open=60` `dry_z=30` `grab_lift=50` `tilt=20` `m13=40`(기본, 20~60).
- 시작할 때 "기다리는 중: get_robot_state" 가 반복되면 → 그 터미널에서 위 `unset/export` 를 안 한 것.
- "No executable found" / "Package 'labper' not found" → `source ~/R_D2/labper/install/setup.bash` 를 안 한 것.

## 4. 작업 환경 (사용자가 알려 준 것)
- 로봇 M0609 + RG2. 칸 좌표 (base mm): 줄 X `{0:718, 1:568, 2:418, 3:268}`, 열 Y `{0:221, 1:71, 2:-79, 3:-229}`, 칸 150 mm. 3 줄(x 268)은 어림값이라 사용자 확인 필요.
- 병(받침) 자리: (1,3)=(571,-225), (0,1)=(718,71), (0,0)=(718,221). 병 6.5 cm 정사각, 높이 19 cm. 초록 받침 7.5 cm, 높이 4 cm.
- 걸레: (2,0) 에 납작하게, 25 x 25 cm. 바닥 Z 25.77 (펜던트로 잰 값).
- 로봇에 **카메라**가 달려 있는데 충돌 모형에 없음 → (1,3) 만 여유를 더 줌 (`m13`). 카메라 크기·위치는 확인 안 됨.
- 프로젝트 조건: 카메라 인식·음성·LLM 은 쓰지 않음 (로봇 센서만).

## 5. 동작과 설계 요점 (wipe_move)
- 순서: 시작 자세 → 그리퍼 60 mm → 걸레 위 → 힘제어로 닿을 때까지 내려감(6 N) → 5 N 누른 채 닫아 집기 → 묶음마다 문지르기 → 묶음 사이·끝은 Z 86 으로 들어 옮기기 → 걸레 자리에 닿을 때까지 내려 놓기 → 시작 자세.
- 문지르기: `task_compliance_ctrl` + `set_desired_force` 로 아래로 `press` N. 옆 힘 30 N 넘거나 바닥에서 +15/-8 mm 벗어나면 멈춤.
- 속도: 문지르기 70 mm/s (가속 200 mm/s², 회전 30 °/s), 빈 공간 120, 바닥 근처 50, 내려가기 10 mm/s, 관절 30 °/s. 실제 평균은 약 56 mm/s (점마다 멈춤).
- 자세: 아래를 보는 자세 (lid_close `PLACE_X` 기준). x 에 따라 기울임: x ≤ 300 은 안쪽 20°, 418~568 은 0°, ≥ 658 은 바깥 20° (팔이 닿게).
  - (0,3) 근처(바깥 구간에서 y -40 → -90)는 바깥 기울기를 12° 로 줄임 (`TILT_03`).
  - 맨 앞 줄 x 760 (`FRONT_X`), x ≥ 700 에서 y < -225 는 안 감 (`REACH_CUT`).
  - (0,3) 끝(x ≥ 700, y < -150)에서는 들거나 내리지 않고 바닥으로 y -150 까지 와서 듦 (`LIFT_ZONE`).
- 경로 계획 `make_plan`: Y 방향 줄(간격 60) → 이어지는 줄끼리 덩어리 → 덩어리 순서·시작 쪽을 모두 해 보고 옮기는 거리가 가장 짧은 것 → 선마다 두 끝 자세를 보간해도 안 부딪히는지 보고 걸리면 나눔.
- 충돌 모형 `collide`: 그리퍼(rg2 STL 을 벌림 60·닫힘 5 mm 로 재서 합친 상자들, 분리축 검사) + 손목 link_6·link_5 (반지름 48/96 mm 원통, 원판 점). 병·받침 상자를 옆으로 `20 + (1,3) 추가`, 위아래로 20 mm 키워서 봄.
  - 팔뚝 link_4 는 J5 따라 바뀌어 계획에서 못 봄 → `wipe_viz` 가 가상 실행 때 TF 로 메쉬 거리를 잼.
- 출발 전 경로 검사 (실제 TCP 로 ikin): 관절 한계, J5 손목 특이점, **J3 < 15° (팔이 거의 펴짐) 면 출발 안 함**, 5 mm 마다 충돌.
- 가상 로봇만: TCP 를 손가락 끝까지 내린 `GripperDA_v1_wipe_sim` (Z 233.56), 기울인 곳은 손가락 모서리만큼 살짝 띄움. 힘·그리퍼는 건너뛰고 가상 그리퍼(`/onrobot/sendCommand`)만 움직임.

## 6. 꼭 알아야 할 함정
1. **같은 /dsr01 브링업이 둘이면 안 됨.** 12-15 오후: 디스커버리 서버(172.24.3.49)에 다른 PC 의 `/dsr01` 이 있는 것으로 보였고, 새 브링업의 spawner 가 "Controller already loaded → Failed to configure" 로 실패, `wipe_move` 는 상태 3(SAFE_OFF)을 받았음 (펜던트는 대기, 흰 등). 이 PC 전용(LOCALHOST)으로 켜니 정상. 다른 PC 의 브링업은 확인 안 됨.
2. `~/.bashrc` 에 디스커버리 서버와 `ROS_SUPER_CLIENT=TRUE` 가 있음. CLAUDE.md 대로 SUPER_CLIENT 는 조회용이라 프로그램·브링업 터미널에서는 끔.
3. 가상 브링업은 실제 브링업이 켜져 있으면 켜지 말 것 (같은 도메인 60·같은 이름). 12-15 에 한 번 겹쳤음 (내 가상 브링업은 그 뒤 끔).
4. Claude 작업 환경에서는 실제 브링업에 `ros2 service call` 이 응답 없음이 여러 번 있었음 (원인 확인 안 됨). 실제 로봇 상태는 사용자 화면·펜던트·`~/.ros/log/<날짜>/launch.log` 로 확인함.

## 7. 실제 로봇 결과 (12-15)
| 실행ID | 내용 | 결과 |
|---|---|---|
| 20261215_120509 | grab | 완료, 잡은 폭 3.5 mm |
| 20261215_120652 | 걸레질 (예전 경로, (1,3) 여유 20) | 완료, 줄 26 |
| 20261215_122412 | dry | 사용자 Ctrl+C |
| 20261215_134139/134209/134359 | 걸레질 | 출발 전 상태 3 (6 절 1번) |
| 20261215_154349 | 걸레질 m13=50 | 묶음 2 다 닦은 뒤 (760,-223) 에서 Z 86 으로 들다 목표 1.4~2.2 mm 앞에서 멈춤. 펜던트 J3 14.39° (특이점 근처) → J3 검사·LIFT_ZONE 추가 |
| 20261215_155212 | 걸레질 | 출발 전 "모드 0 설정: 컨트롤러 응답 없음" (원인 확인 안 됨) |
| **20261215_155242** | 걸레질 m13=50 | **완료**, 줄 28, 잡은 폭 9.9 mm |

가상 로봇(m13=50) 메쉬 기준 가장 가까운 거리: 병(1,3) 43 mm (link_4 팔뚝이 x 318 y -287 에서 병 위 39 mm), 병(0,1) 30, 병(0,0) 51, 받침(0,1) 41, 책상 뚫림 0.

## 8. 남은 일 / 확인 안 된 것
- 카메라 위치·크기 (특히 팔뚝 쪽이면 x 318 y -287 근처가 병 (1,3) 위 39 mm 로 지나감). 지금은 `m13=50` 으로 돌림.
- 3 줄(x 268) 좌표가 맞는지.
- 바닥 Z 25.77 이 손끝이 닿을 때의 TCP Z 인지 (실제 grab 에서 닿은 Z 23.7, -2.1 mm).
- 묶음 2 시작 때 Z 33.9(+8.1 mm)에서 닿음: 걸레가 접힌 것으로 보지만 확인 안 됨.
- 로봇 쪽 줄(x 208~263) 가운데는 가상 ikin(TCP_SIM) 으로 J3 132~143° 지만 실제 로봇은 통과했음.
- 안 닦이는 곳: (0,3) 뒤쪽·끝, (2,3) 아래쪽, (1,2) 의 (1,3) 쪽 끝, x 318 y -83~-160 (손목이 병 (1,3) 위로 가서 들어서 건넘).
- 다른 PC 의 `/dsr01` 브링업 정체 (6 절 1번).
- **커밋 안 함.** 커밋할 것: `labper/src/labper/labper/wipe_move.py`, `wipe_viz.py`, `labper/src/labper/rviz/wipe.rviz`, `labper/src/labper/setup.py`, `labper/work.log`, `labper/lid_open_troubles.md`, 이 문서.

## 9. 원격 main 을 받으며 한 일 (되돌릴 때)
- 받기 전 로컬 변경은 `git stash` 의 `stash@{0}` ("2026-12-15 원격 main 받기 전 로컬 변경 …") 와 `~/R_D2_backup_20261215/` (patch·tgz) 에 있음.
- 원격 내용으로 덮어 버린 것: `pour_target.py` 의 refill 모드, `lift_test.py`, `weigh_test.py`, 옛 `rokey/setup.py`. 필요하면 `git stash show -p stash@{0}` 에서 꺼냄.

## 10. 작업 중 쓴 보조 스크립트 (저장소 밖, 지워질 수 있음)
`/tmp/claude-1000/s/749058360432/scratchpad/` (임시 폴더, 재부팅하면 없어질 수 있음):
- `grip_shape.py`·`grip_local.py`·`arm_local.py`·`dae_pts.py`: 가상 로봇 TF + 메쉬로 그리퍼·손목 크기 재기 (충돌 모형의 근거)
- `reach03.py`·`reachplan.py`: 가상 ikin 으로 (0,3) 근처·계획 전체 도달 확인
- `speed.py`: TF 로 손끝 속도 재기
- `env.sh`: 가상 시험용 환경 (LOCALHOST, 도메인 60)
