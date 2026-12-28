# Palletrone 수정 목록 — RC 감도와 기존 로컬 제어 변경

작성일: 2026-11-19. 브랜치: `codex/palletrone-rc-stick-response-20261119`.

## 작업 기준과 보존

- 실제 작업본: `/home/mrl-gcs/Downloads/PX4-Modifying`, 시작 브랜치 `main`, 시작 HEAD `2720b822dc9a946530d335aa5ce5ba8edc2590e1`.
- 적용 가능한 `AGENTS.md`는 발견되지 않았다. GitHub 원본으로 로컬 파일을 대체하지 않았다.
- 먼저 기존 미커밋 변경 38개 파일을 보존하고, 이번 RC 감도 변경을 별도 커밋으로 분리했다. GitHub 보존 커밋은 `40f3672671`이며 로컬 보존 커밋 `560f1374a5`와 파일 트리 SHA가 같다.
- 기존 빌드 수정은 시작 HEAD에 포함되어 있다. Git 태그, remote, CI 설정, `EKF2_SYMFORCE_GEN=OFF`, 기존 생성 디렉터리를 보존했다.
- fully actuated 힘·자세·토크 제어, 모터·서보 allocation, Offboard 전용 입력 분리 및 AUTO_LAND yaw reset 수정을 유지했다.
- 기체 접속, 파라미터 쓰기, 펌웨어 업로드, Arm, 모터 구동, 비행 명령은 수행하지 않았다.
- 이 PC의 Git HTTPS 인증이 없어 인증된 GitHub 연결 도구로 동일한 파일 트리를 게시했다. 기존 로컬 커밋도 `codex/palletrone-rc-stick-response-20261119-local-history` 브랜치에 보존한다.

## 이번 RC 변경

기존 Palletrone POSCTL은 `MPC_HOLD_DZ`(기본 0.1) 이후 선형 비율에 `MPC_VEL_MANUAL`(기본 10 m/s)을 곱했다. `MPC_XY_MAN_EXPO`가 존재해도 이 입력 경로에서는 읽지 않았다. 따라서 기본값 기준 전방 25% 입력에 1.67 m/s가 배정됐다. 이것은 확인한 코드 동작이며, 실기 저장 파라미터는 읽지 않았다.

| 파일 | 변경 이유와 내용 |
|---|---|
| `src/modules/mc_pos_control/ManualPositionReference.hpp` | XY 데드존 재정규화 뒤 PX4 `math::expo`를 적용. 기본 설정 20% 데드존·2 m/s·Expo 0.6. 유효하지 않은 입력/Expo는 이동 명령을 만들지 않음 |
| `src/modules/mc_pos_control/MulticopterPositionControl.cpp` | 새 수동 상한과 기존 제한의 최솟값 사용. XYZ·legacy Z·Position 이륙 의도의 데드존 통일. 기존 Expo 파라미터 연결 |
| `src/modules/mc_pos_control/MulticopterPositionControl.hpp` | `PAL_RC_DZ`, `PAL_RC_VXY`, `MPC_XY_MAN_EXPO` 파라미터 구독 |
| `src/modules/mc_pos_control/palletrone_manual_params.c` | 새 파라미터 기본값·단위·범위·적용 모드 정의 |
| `validation/palletrone_manual_reference_test.cpp` | 중앙 오차, 경계 연속성, 부분 입력 속도, Expo, 방향별 속도 제한, 잔여 속도 제동 및 Z 독립성 검증 |
| `Documentation/palletrone_manual_position.md` | 현재 입력 경로·파라미터 설명 갱신, 초기 검증 이력과 구분 |
| 이 문서 | 기존 로컬 변경과 이번 수정, 설정, 검증 및 적용 절차 기록 |

RC 입력 흐름:

`manual_control_setpoint → 유효성/시각 검사 → 데드존 → XY Expo → 대각선 벡터 제한 → 방향별 속도 → 현재 yaw로 NED 변환 → 가감속 제한 → 위치 적분과 속도 FF → 기존 위치/속도 제어 → body 힘·자세·토크 → 기존 allocation`

Z는 같은 데드존 밖에서 선형 속도 입력을 사용하며 XY Expo는 적용하지 않는다. XY/Z의 Move/Brake/Hold는 독립적으로 유지된다. 중앙 오차 ±0.15에서도 제동하며, 실제 잔여 속도가 있으면 즉시 해제 위치를 잠그지 않는다. 정지 후 저장한 목표는 외란을 따라 이동하지 않는다. yaw 조작·RC 채널 보정·Altitude의 XY 자세 입력 방식은 바꾸지 않았다.

## 조절할 파라미터

| 파라미터 | 소스 기본값 | 단위/범위 | 적용 |
|---|---:|---|---|
| `PAL_RC_DZ` (신규) | 0.20 | 정규화 입력, 0–0.5 | Position XYZ, legacy 수동/Altitude Z, Position 상승 이륙 의도 |
| `PAL_RC_VXY` (신규) | 2.0 | m/s, 0.1–10 | Position 수평 목표 속도 및 위치 보정을 합친 최종 속도 상한 |
| `MPC_XY_MAN_EXPO` (기존) | 0.60 | 비율, 0–1 | XY 중앙 감도. 0=선형, 1=3차. 기존 저장값 존중 |
| `MPC_HOLD_DZ` (기존) | 0.10 | 정규화 입력 | 실제 데드존은 `max(PAL_RC_DZ, MPC_HOLD_DZ)` |
| `MPC_VEL_MANUAL` / `MPC_XY_VEL_MAX` (기존) | 10 / 10 | m/s | 실제 수동 상한은 두 값과 `PAL_RC_VXY` 중 최솟값 |
| `MPC_VEL_MAN_BACK` / `MPC_VEL_MAN_SIDE` (기존) | -1 / -1 | m/s | 음수는 공통 상한 사용. 별도 낮은 후방/좌우 제한은 유지 |

새 파라미터는 이미 저장된 `MPC_VEL_MANUAL=10` 때문에 새 기본 감도가 적용되지 않는 문제를 피하면서 AUTO/Offboard의 속도 설정을 보존하기 위해 추가했다. 기존 파라미터를 코드에서 강제로 다시 저장하거나 초기화하지 않는다. 새로운 펌웨어에서 이 이름의 저장값이 없다면 신규 기본값을 사용한다. `MPC_XY_VEL_ALL`의 기존 파생 설정 갱신도 `PAL_RC_VXY`를 덮어쓰지 않는다.

아래는 다른 축 입력이 0일 때, 보정·정규화된 `manual_control_setpoint.pitch` 기준이다. 송신기 물리 이동량과는 RC 보정/송신기 Expo에 따라 차이가 날 수 있다. 가감속 완료 후 추종 오차·이륙 제한 등에 걸리지 않는 속도 명령을 비교했다.

| 전방 입력 크기 | 이전 기본값 (m/s) | 새 기본값 (m/s) |
|---:|---:|---:|
| 0.15 | 0.556 | 0 |
| 0.20 | 1.111 | 0 |
| 0.25 | 1.667 | 0.0503 |
| 0.50 | 4.444 | 0.3633 |
| 0.80 | 7.778 | 1.1063 |
| 1.00 | 10.000 | 2.0000 |

곡선은 데드존 밖의 재정규화 값 `s`에 대해 `(1-e)*s + e*s³`, `e=MPC_XY_MAN_EXPO`다. 전후·좌우 대칭이며 끝까지 밀면 설정 상한에 도달한다. 대각선 속도의 크기도 상한으로 제한한다. 기존 가감속 한계는 그대로라 입력이 커져도 피드포워드가 순간적으로 뛰지 않는다. 모드 진입 시 이미 상한보다 빠르게 이동 중이면 측정 속도에서 제동하므로 속도를 즉시 상한으로 잘라 버리지는 않는다.

앞서 논의한 `PAL_RC_HGT=15 m`, `PAL_RC_VZ=0.4 m/s`는 사용자가 기체에서 조정할 값이다. 이번에 저장값을 읽거나 바꾸지 않았으며, 소스 기본값도 1.5 m / 0.2 m/s 그대로다. 스로틀 중앙 범위는 넓어지지만 최대 상승 높이와 최대 상승/하강 속도를 변경한 것은 아니다.

## 함께 게시하는 기존 로컬 변경

아래는 이번 감도 작업 전부터 있던 변경이다. 새 브랜치가 현재 기체용 기능을 포함하도록 별도 보존 커밋에 담았다.

| 기능 | 관련 파일/문서 |
|---|---|
| 수동 RC 속도→위치 생성, 독립 XYZ 제동/유지, EKF reset, 모드 전환 | `mc_pos_control/ManualPositionReference.hpp`, `MulticopterPositionControl.*`, `PositionControl.*`, `palletrone_manual_params.c`, 모듈 `CMakeLists.txt`; [기존 설명](palletrone_manual_position.md) |
| position-only Offboard, 잘못된 목표 처리, heartbeat loss 이후 명시적 재진입 | `OffboardPositionReference.hpp`, `src/lib/palletrone/OffboardPositionPolicy.hpp`, `commander/HealthAndArmingChecks/checks/offboardCheck.cpp`, `commander/failsafe/{failsafe,framework}.cpp`; [기존 설명](palletrone_offboard_position.md) |
| ROS trajectory 입력을 AUTO 생산자와 분리 | `uxrce_dds_client/dds_topics.yaml`, `dds_topics.h.em`, `generate_dds_topics.py`, `msg/TrajectorySetpoint.msg`의 별도 uORB alias |
| Offboard→AUTO_LAND에서 과거 heading reset 재적용 방지 | `FlightModeManager.cpp`, `tasks/FlightTask/FlightTask.cpp`; [원인·검증 기록](palletrone_land_yaw_reset.md) |
| 기존 진단과 회귀 검사 | `msg/MulticopterPositionControlStatus.msg`, `logger/logged_topics.cpp`, `PositionControlTest.cpp`, `validation/palletrone_*` 및 실행 스크립트 3개 |
| 수동 실행용 ROS 예제 | `Tools/palletrone/offboard_position_example.py` — 이번 작업에서 실행하지 않음 |
| 사용자 allocator 수정 | `ControlAllocator.cpp`의 `xi=+0.01`, `.hpp`의 `zc=0.0f`를 그대로 보존. 이번 감도 작업에서 allocator를 편집하지 않음 |

모드별 제어권은 POSCTL=RC reference, OFFBOARD=검증된 외부 absolute NED XYZ/yaw, AUTO=기존 AUTO trajectory다. Offboard 수신 alias와 AUTO trajectory 분리를 유지하며 새 RC 데드존/Expo/속도 상한은 외부 목표에 적용하지 않는다.

## 검증

저장소 루트에서 실행했다.

```sh
bash validation/run_palletrone_manual_tests.sh
bash validation/run_palletrone_offboard_tests.sh
bash validation/run_palletrone_land_yaw_tests.sh
make px4_fmu-v6c_default
```

| 검사 | 결과 |
|---|---|
| 실제 C++ 수동 reference | 14개 시나리오 통과. 부분 입력·중앙 경계·Expo 추가, 잔여 실제 속도에서 제동·유지, XY/Z 독립성 포함 |
| PositionControl / ControlMath / Takeoff / commander 모드 | 30개 통과 |
| Offboard reference / policy | 16개 통과 |
| 실제 Commander failsafe | 7개 통과 |
| DDS 생성/분리 | Python 3개 통과 |
| 실제 FlightTask / FlightModeManager 착륙 yaw | 11개 통과. 과거 reset 재적용 방지와 새 reset 1회 적용, ±π, 반복 Land 포함 |

`make px4_fmu-v6c_default` 성공. 커밋 후 빌드 기준 FLASH 1,786,164 B / 1,920 KiB (90.85%), AXI SRAM 61,632 B / 512 KiB (11.76%). 기존 `MinSizeRel`, `EKF2_SYMFORCE_GEN=OFF`를 유지했다. 생성된 `parameters.xml`에도 `PAL_RC_DZ=0.2`, `PAL_RC_VXY=2.0`, 기존 Expo·높이·수직 속도 기본값이 각각 한 번씩 포함됨을 확인했다.

산출물: `build/px4_fmu-v6c_default/px4_fmu-v6c_default.px4`, 같은 디렉터리의 `.elf`, `.bin`. 생성 산출물은 GitHub 소스 커밋에 포함하지 않는다. `git diff --check` 통과. 보존 커밋의 38개 파일 내용을 작업 전 스냅샷과 SHA-256으로 비교해 일치함을 확인했다.

호스트 검사 총 81개가 통과했으며, 기체 동역학을 재현하는 비행 검증은 아니다. SITL 및 실제 기체 검증은 수행하지 않았다.

## 사용자 적용과 확인

1. 이 브랜치를 기준으로 빌드한 `.px4` 파일을 사용자가 평소 절차로 적용한다. 새 파라미터 추가와 Expo 연결 때문에 기존 펌웨어에서 파라미터 변경만으로 이번 코드 변경 전체를 적용할 수는 없다.
2. QGC에서 `PAL_RC_DZ=0.20`, `PAL_RC_VXY=2.0`, `MPC_XY_MAN_EXPO=0.60`인지 확인한다. 기존 높이/수직 속도 설정은 별도로 확인하며 전체 파라미터 초기화는 하지 않는다. 이후 이 세 감도 값은 펌웨어 재빌드 없이 조절할 수 있다.
3. 프로펠러 제거·Disarm 상태에서 `listener manual_control_setpoint`, `mc_pos_control status`로 중앙 오차와 축 부호를 확인한다. 이 상태에서는 목표 적분/공중 XY 이동이 억제되므로 움직이지 않는 것이 정상이다. 이번 작업에서 Arm이나 모드 변경 명령을 자동 실행하지 않았다.
4. 실제 추종 속도·제동 거리·수평 이동 중 고도 유지·중앙 감각은 별도 실기 검증이 필요하다. `manual_control_setpoint`, `vehicle_status`, `vehicle_control_mode`, `vehicle_land_detected`, `vehicle_local_position`, `multicopter_position_control_status`의 XY/Z phase·목표/FF, `vehicle_local_position_setpoint`를 함께 기록한다. 기존 force/servo 로그와 비교한다.

기존 두 비행 로그에서 보고된 Avionics Power low(약 4.74–4.80 V)는 별도 하드웨어 점검 사항이다. 이번 감도 변경이나 이전 yaw reset 원인의 근거로 취급하지 않는다.
