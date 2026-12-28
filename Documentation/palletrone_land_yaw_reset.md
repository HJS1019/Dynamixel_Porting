# Offboard → AUTO_LAND yaw 급변: reset counter 초기화 수정

2026-11-09, 현재 로컬 작업본 기준.

## 작업본과 보존 범위

- 경로: `/home/mrl-gcs/Downloads/PX4-Modifying`
- 브랜치: `main`
- HEAD: `2720b822dc9a946530d335aa5ce5ba8edc2590e1`
- Git describe / 펌웨어 git_identity: `v1.14.0-4-g2720b822dc`
- 상위 경로 및 저장소에서 적용할 `AGENTS.md`를 찾지 못했다.
- 작업 시작 시 RC 위치 목표 생성, Offboard 전용 DDS/목표 처리, Commander failsafe, allocator 및 진단 관련 미커밋 변경이 있었다. 이 변경을 포함한 로컬 파일을 기준으로 조사했다. 공개 GitHub 파일로 교체하지 않았다.
- `offboard_trajectory_setpoint` 구독과 DDS alias, 별도 OffboardPositionReference, AUTO_LAND 목표 처리 분기가 실제 작업본에 존재함을 확인했다.
- 시작 상태의 diff, 95개 파일의 내용/해시, 기존 `.px4`, CMakeCache를 `/tmp/palletrone-land-yaw-baseline-fvdn6ajb/`에 보관했다. 작업 후 기존 파일 중 내용이 바뀐 것은 아래의 생산 코드 두 파일뿐이다. 테스트/문서는 새 파일이다.
- 기체에 접속하지 않았으므로 이 작업본과 실제 탑재 바이너리의 비트 단위 동일성을 독립적으로 확인한 것은 아니다. 사용자가 지정한 로컬 빌드 작업본을 기준으로 작업했다.

RC 속도 입력 기반 위치 목표, position-only Offboard XYZ/yaw, DDS/AUTO trajectory 분리, Palletrone 힘/자세/토크 및 모터/서보 allocation, Commander failsafe는 변경하지 않았다. LattePanda ROS/px4_msgs/서보 배열/J1/payload도 수정하지 않았다. commit/push/pull/remote/태그 변경, 생성 디렉터리 정리, 업로드 또는 실제 기체 명령 전송은 수행하지 않았다.

## 로그에서 제공받은 사실과 코드에서 확인한 사실

`log_303_2026-11-9-16-08-10.ulg`, `log_304_2026-11-9-16-22-08.ulg`는 작업 디렉터리 및 Downloads·`/tmp` 검색에서 찾지 못했다. 아래 수치는 **사용자가 제공한 분석 결과**이며 이 작업에서 ULog를 재분석하지 않았다.

| 항목 | 로그 303 | 로그 304 |
|---|---:|---:|
| AUTO_LAND 진입 [s] | 18.023942 | 24.174695 |
| 직전 heading [deg] | 100.333 | 101.092 |
| 직전 Offboard yaw [deg] | 100.632 | 101.368 |
| 첫 AUTO yaw [deg] | 200.906 | 202.722 |
| 첫 AUTO yaw − 직전 heading [deg] | +100.572 | +101.630 |
| 저장된 delta_heading [deg] | +100.571 | +101.647 |

두 로그의 heading_reset_counter는 1로 일정했고 전환 때 새로운 reset이 없었다고 전달받았다. RC yaw=0, MPC_LAND_RC_HELP=0, GNSS yaw 융합 유지, 자력계 융합 비활성이라는 분석도 제공받은 사실이다. 이 정보를 새롭게 계측했다고 주장하지 않는다.

**제시된 가설과 같은 결함을 현재 로컬 코드에서 확인했고 실제 C++ 실행으로 재현했다.**

1. `FlightModeManager::start_flight_task()`는 Offboard에서 보통 `FlightTaskIndex::None`을 선택한다. 현재 Offboard 제어는 mc_pos_control의 전용 reference가 수행하므로 이 상태에서 FlightTask가 없는 것이 정상이다.
2. NAV_LAND는 `Commander.cpp`에서 AUTO_LAND 모드 변경을 요청한다. Navigator의 `Land::on_activation()` → `MissionBlock::set_land_item()`은 착륙 위치를 만들고 yaw를 NaN으로 둔다.
3. AUTO flag가 켜지면 `switchTask(Auto)`가 새 task를 만든다. 수정 전에는 이전 task 유무와 무관하게 `last_reset_counters{}`를 준비하고, 새 task 활성화 뒤 항상 그 값을 `setResetCounters()`로 덮어썼다. 이전 task가 없으면 다섯 counter가 모두 0이었다.
4. 새 task의 `updateInitialize()`는 local position 표본을 읽고 현재 heading/위치/속도를 평가한다. `FlightTaskAuto::activate()`는 `_yaw_sp_prev`를 유효한 이전 task yaw 또는 **이미 EKF 보정된 현재 heading**으로 초기화한다.
5. 첫 `FlightTaskAuto::update()`는 `FlightTask::update()`의 `_checkEkfResetCounters()`를 먼저 호출한다. 내부 heading counter 0과 현재 표본 counter 1이 달라, 새로운 reset이 없어도 과거 `delta_heading`을 reset event로 취급했다.
6. `FlightTaskAuto::_ekfResetHandlerHeading()`이 `_yaw_sp_prev += delta_psi`를 실행한다. 이후 `_prepareLandSetpoints()`의 `_land_heading`은 원래 heading 쪽에 남아 있고, `_limitYawRate()`는 이미 틀어진 `_yaw_sp_prev`를 기준으로 목표를 제한한다. 따라서 첫 목표가 과거 delta만큼 이동하고 이후 원래 착륙 heading 쪽으로 돌아오는 형태가 된다. 첫 주기의 dt가 매우 작으면 제한기가 되돌릴 수 있는 각도도 작다.
7. `MulticopterPositionControl`의 AUTO_LAND 분기는 유한한 AUTO trajectory yaw를 최종 yaw 목표에 그대로 반영한다. 외부 DDS alias나 RC yaw가 그 목표에 다시 더해지는 경로는 이번 현상의 발생 지점이 아니다.

이 재현은 제공된 로그의 특징과 일치한다. 실제 기체의 회전량/각속도, 각 센서의 원시 데이터까지 재현하거나 비행 원인을 실기 재시험으로 확정한 것은 아니다.

## 최소 수정

| 생산 코드 | 변경 |
|---|---|
| `src/modules/flight_mode_manager/tasks/FlightTask/FlightTask.cpp` — `FlightTask::activate()` | `updateInitialize()`가 평가한 **동일한 cached local position 표본**의 xy/vxy/z/vz/heading reset counter를 활성화 기준으로 설정한다. 별도 subscription update/copy를 하지 않는다. |
| `src/modules/flight_mode_manager/FlightModeManager.cpp` — `switchTask()` | 이전 활성 task가 있었는지 생성 전에 저장한다. 실제 이전 task에서 목표를 인계받은 경우에만 그 task의 counter로 덮어쓴다. 이전 task가 없으면 새 활성화 기준을 유지한다. |

초기화와 reset 처리는 다음과 같이 구분된다.

- **새 시작:** 현재 추정값으로 목표를 초기화했으므로 그 표본의 counter까지 이미 반영된 상태다. 과거 delta를 재적용하지 않는다.
- **활성 task 간 인계:** 이전 목표와 이전 counter를 함께 전달한다. task 전환 직전에 발생해 아직 처리되지 않은 reset은 새 task가 기존 handler로 처리할 수 있다.
- **활성화 이후 새 reset:** 다음 표본의 counter가 기준과 다르면 기존 `_checkEkfResetCounters()` 및 handler를 정확히 한 번 실행한다. 새 표본이 activate 직후 도착한 경우도 포함한다.
- **reActivate:** 현재 cached 상태에서 목표를 다시 만드는 기존 동작과 기준 counter를 맞춘다. 그 이후 새 표본의 reset은 계속 검출한다.

counter를 매 주기 무조건 덮어쓰지 않는다. reset handler, `FlightTaskAuto.cpp`, yaw rate limiter, 착륙 heading 저장 방식 및 RC yaw 도움 정책은 수정하지 않았다. ±π의 최단 각도 차이는 기존 `wrap_pi()`를 그대로 사용한다. 같은 Auto task에 대한 `switchTask()`는 기존의 즉시 반환을 유지하므로 이미 착륙 중인 NAV_LAND 재요청이 task를 새로 만들지 않는다.

MPC_YAWRAUTO_MAX, MC_YAWRATE_MAX, yaw gain, GPS_YAW_OFFSET, EKF2_GPS_CTRL, EKF2_MAG_TYPE, arming check, ROS timeout 및 기타 파라미터는 변경하지 않았다.

## 회귀 테스트

추가 파일:

- `validation/palletrone_land_yaw_test.cpp`
- `validation/palletrone_flight_task_test_support.hpp/.cpp`
- `validation/run_palletrone_land_yaw_tests.sh`

테스트는 실제 `FlightModeManager.cpp`의 Run/task 선택/switchTask/목표 발행, `FlightTask.cpp`, `FlightTaskAuto.cpp`, yaw limiter, smoothing/utility 코드를 컴파일해 실행한다. reset observer는 실제 handler를 호출하면서 횟수와 전후값만 기록한다. 문제 로직을 별도 Python 모형으로 재작성하지 않았다.

호스트 어댑터는 시간, 파라미터 저장소, 메모리 토픽 전송과 작업 큐만 대체한다. task factory는 시험에 필요한 실제 Auto/Failsafe task 생성으로 제한했다. `-fno-access-control`은 호스트 테스트가 내부 상태를 검사하기 위한 옵션이며 펌웨어 빌드에는 추가하지 않았다. POSIX/SITL 헤더 사용은 호스트 컴파일을 위한 것으로, 시뮬레이터나 기체를 실행한 것이 아니다. 반복 NAV_LAND 테스트는 FMM에 도달한 명령과 모드 상태를 입력한 것이며 실제 Commander ACK 통신 왕복 시험은 아니다.

수정 전 C++ 재현 결과:

```text
entry heading=100.000 deg, first AUTO yaw=-160.000 deg, delta=100.000 deg
PastHeadingResetMustNotBeReappliedOnOffboardToLand: FAILED
```

−160°는 여기서 200°와 같은 방향이고, wrap을 고려한 실제 목표 변화가 +100°다. 같은 조건의 수정 후 결과:

```text
entry heading=100.000 deg, first AUTO yaw=100.000 deg, delta=0.000 deg
[ PASSED ] 11 tests.
```

11개 검증 항목:

1. 이전 task 없음, counter=0 → 현재 heading으로 정상 시작.
2. 이전 task 없음, counter=1, 과거 delta≈100°, heading≈100° → 첫 목표와 이후 3초 목표 유지, reset 재처리 없음.
3. 다섯 counter가 모두 nonzero → 같은 표본 기준 초기화, 과거 delta 재처리 없음.
4. 초기화 뒤 실제 heading reset → 기존 yaw 기준에 delta가 한 번 더해진 뒤 기존 제한기 실행.
5. activate와 첫 update 사이에 새 표본/reset 도착 → 초기화에 다른 표본을 섞지 않고 다섯 reset을 각각 한 번 처리.
6. 기존 활성 Failsafe task → Auto → 이전 yaw/위치 smoothing 목표 인계 및 미처리 reset 보존.
7. +179° → −179°의 최단 방향 전환.
8. −179° → +179°의 최단 방향 전환.
9. 반복 NAV_LAND와 실제 heading 외란 → task 재활성화/heading 재저장 없음.
10. reset counter 255 → 0 wrap에서도 새 reset 한 번 검출.
11. reActivate 후 새 heading reset 검출 유지.

| 실행 명령 | 결과 |
|---|---|
| `bash validation/run_palletrone_land_yaw_tests.sh` | 새 회귀 11개 통과 |
| `bash validation/run_palletrone_manual_tests.sh` | 기존 RC 시나리오 11개 + 제어/모드 gtest 30개 통과 |
| `bash validation/run_palletrone_offboard_tests.sh` | Offboard 16개 + Commander 7개 + DDS 생성 경로 3개 통과 |
| `git diff --check` | 통과 |
| `make px4_fmu-v6c_default` | 성공, 정상 빌드 산출물 갱신 |

로그: `/tmp/palletrone-land-yaw-before.log`, `palletrone-land-yaw-after.log`, `palletrone-land-yaw-rc-regression.log`, `palletrone-land-yaw-offboard-regression.log`, `palletrone-land-yaw-build.log`.

## 펌웨어 산출물과 남은 적용 절차

산출물: `/home/mrl-gcs/Downloads/PX4-Modifying/build/px4_fmu-v6c_default/px4_fmu-v6c_default.px4`

SHA-256:

```text
94b609580a90815aad88b7e2f960a83a4fad4519ae10416b3f10116d144befb5
```

FLASH 1,785,556 B / 1,966,080 B (90.82%). 수정 전 대비 48 B 증가했다. board_id=56, board_revision=0, git_identity와 펌웨어 버전 메타데이터를 유지했다. CMakeCache는 작업 시작본과 바이트 단위로 동일하며 `EKF2_SYMFORCE_GEN=OFF`도 그대로다. 미커밋 수정이므로 HEAD/git_identity만으로 새 바이너리를 구분할 수 없어 위 해시를 함께 기록한다.

이 작업에서 업로드, 하드웨어 접속, 프로펠러 제거 기체 시험, SITL/실기 비행은 수행하지 않았다. 빌드 성공은 비행 검증 결과가 아니다.

사용자 적용은 다음 범위면 된다.

1. 현재 파라미터와 사용 중인 펌웨어를 보관한 뒤, 사용자가 QGC에서 위 `.px4`를 Custom Firmware로 직접 선택한다. 파라미터 초기화나 yaw/EKF 튜닝 변경은 이번 수정에 필요하지 않다. ROS hover_land·px4_msgs·서보 코드는 변경할 필요가 없다.
2. 프로펠러 제거 상태에서 입력/모드 전환 시 `vehicle_local_position`의 heading/reset counter/delta, `trajectory_setpoint.yaw`, `vehicle_local_position_setpoint.yaw`, `vehicle_attitude_setpoint`, `vehicle_status`를 비교한다. 유효 상태/모드 검사를 우회하지 않는다. 원래 heading counter가 nonzero이고 delta가 남아 있어도 새 reset 없이 Land 목표가 그 delta만큼 움직이지 않아야 한다.
3. 사용자가 별도로 수행할 Palletrone 비행 검증에서는 기존 상대 상승 → hover → Land 순서의 전환 직전·직후를 ULog로 비교한다. heading/reset counter, AUTO yaw, 최종 yaw, body yaw rate 목표/실제값, torque 및 서보/모터 출력이 필요한 기록이다. 반복 Land 요청에서도 목표가 유지되는지 확인한다. 실제 회전·착륙 안정성은 이 단계에서 검증해야 한다.

두 로그의 Avionics Power low 약 4.74–4.80 V 경고는 제공받은 별도 하드웨어 점검 사항이다. 전원 모듈/배선/커넥터와 부하 시 전압을 따로 확인해야 한다. 그 경고만으로 AUTO yaw 목표가 과거 delta_heading만큼 변한 원인을 설명하지 않는다.
