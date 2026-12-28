# Palletrone ROS 2 위치 Offboard 구현·검증 기록

현재 로컬 수정본 기준, 2026-11-04. RC 속도 입력 기반 위치 목표와 기존 Palletrone 힘/토크·서보/모터 할당 구조를 보존했다. GitHub 버전으로 파일을 교체하지 않았다. 커밋/push/remote/태그 변경, 생성 디렉터리 정리, 업로드, 실제 ROS graph 실행, Arm/모드/모터 명령 전송은 수행하지 않았다.

## 확인된 기존 문제

- DDS subscriptions에 `/fmu/in/trajectory_setpoint`가 없었다. Offboard heartbeat와 VehicleCommand 입력, 요청된 검증용 출력은 이미 있었다.
- `MulticopterPositionControl`의 AUTO 판별에 OFFBOARD가 없어서 OFFBOARD가 legacy 수동/custom 분기로 들어갔다. `base + manual + custom` 위치 목표를 만들고 custom velocity를 섞을 수 있었다.
- AUTO의 trajectory freshness는 모드 진입 이후 샘플이고 500 ms 이내여야 한다. 이 조건을 Offboard에 재사용하면 heartbeat가 살아 있어도 한 번 받은 위치 목표를 유지할 수 없다.
- DDS를 단순히 공유 `trajectory_setpoint`에 연결하면 ROS publisher가 AUTO/LAND 전환 뒤에도 FlightModeManager의 목표를 덮어쓸 수 있다. nav_state 분기만으로는 생산자 출처를 구분할 수 없다.
- takeoff intent는 RC 상승 스틱 또는 AUTO/constraints 경로에만 있었다. Offboard 상승 목표가 takeoff state machine에 전달되지 않았다.
- 기존 PositionControl은 invalid input에서 false를 반환하면서 이전 힘 출력을 남길 수 있었다. 호출부는 같은 잘못된 입력으로 재시도하고 그 출력을 발행했다.
- Commander mode fallback은 기본 `WhenConditionClears` 해제 조건을 사용했다. heartbeat 복구만으로 Offboard fallback이 해제될 수 있는 조건을 실제 failsafe 코드 테스트로 확인했다.

위 항목은 코드에서 확인한 결함이다. 실제 비행 로그, 수신 지연, 서보 반응, 고도 유지 성능을 확인한 결과는 아니다.

## 실제 처리 경로와 좌표계

```text
ROS /fmu/in/offboard_control_mode ─→ uXRCE 시간 변환 ─→ offboard_control_mode
                                                        ├→ Commander 검사/flags/failsafe
                                                        └→ 목표 생성기 heartbeat 검사
ROS /fmu/in/trajectory_setpoint ─→ uXRCE 시간 변환
                              └→ offboard_trajectory_setpoint (DDS 전용 uORB alias)
                                   └→ OffboardPositionReference 검증/유지
                                        └→ mc_pos_control의 OFFBOARD 선택
                                             └→ XYZ/yaw + 내부 velocity FF=0
                                                  └→ 기존 PositionControl
```

외부 XYZ는 local NED 절대 위치[m], yaw는 NED yaw[rad]다. XYZ를 현재 yaw로 회전하지 않으며 현재 위치, RC/base/custom 오프셋을 더하지 않는다. 시작점보다 h m 상승하려면 ROS에서 `[x_start, y_start, z_start - h]`를 계산한다. 수평 목표만 바꾸고 같은 z를 보내면 보관된 z는 그대로다.

PositionControl은 local 위치 오차에서 local 속도 목표를 만들고 기존 속도 제한을 적용한다. 속도 오차와 가속도 추정치를 현재 자세의 `R.transpose()`로 body에 변환해 기존 PID와 힘 계산을 수행한다. `flag_control_position_enabled`가 실제 Commander에서 true여야 XY 힘이 유지된다. 이 플래그를 강제로 켜지 않았다. 지원되는 position Offboard는 기존 `ModeUtil/control_mode.cpp`에서 position/velocity/altitude/climb-rate/acceleration/attitude/rate/allocation 플래그를 켠다.

최종 경로는 `vehicle_attitude_setpoint.thrust_body` → `mc_att_control`의 `vehicle_rates_setpoint.thrust_body` → `mc_rate_control`의 `vehicle_thrust_setpoint`/`vehicle_torque_setpoint` → 기존 `ControlAllocator`다. roll/pitch 자세 목표는 기존 Position 제어처럼 수평이고 yaw만 외부 목표다. 목표 위치를 body 좌표로 바꾸는 것과 **속도 오차를 body 힘 제어에 변환하는 것**은 서로 다른 단계다.

커스텀 제어의 질량 8 kg, body 축별 가속도 제한, 중력 보상 비활성 상태, 게인 및 모터/서보 할당식은 바꾸지 않았다. 현 allocator는 torque XYZ와 body Fz로 모터를 할당하고 기존 `servo_angle` 입력을 반영한다. Fx/Fy를 이용하는 외부 서보 제어가 실제로 실행되는지는 이 저장소만으로 확인할 수 없다. 따라서 이번 구현은 외부 목표의 수신과 기존 제어 경로 연결이며, 수평 힘 실현/호버 성능을 새로 검증한 것은 아니다.

## 지원하는 메시지 조합

| 메시지/필드 | 허용값 | 처리 |
|---|---|---|
| OffboardControlMode.position | true | 위치 Offboard |
| velocity, acceleration, attitude, body_rate, thrust_and_torque, direct_actuator | 모두 false | 하나라도 true면 미지원 모드 |
| TrajectorySetpoint.position[0..2] | 모두 finite | local NED 절대 XYZ |
| yaw | finite 또는 NaN | finite는 갱신, NaN은 진입 heading/마지막 유효 yaw 유지 |
| velocity, acceleration, jerk 각 원소 | NaN 또는 정확히 0 | 미사용, 내부 FF는 모두 0 |
| yawspeed | NaN 또는 정확히 0 | 미사용, 내부 yaw rate는 0 |
| timestamp | 유효한 송신 시각[µs] | uXRCE 동기화 후 PX4 시각에서 검사 |

NaN인 미사용 필드를 내부 PositionControl에 전달하지 않는다. 0은 기본 초기화된 ROS 메시지와의 호환을 위해 미사용값으로 허용한다. 비영(非零) velocity/acceleration/jerk/yawspeed, position의 NaN/Inf, yaw의 Inf는 거부한다. velocity-only/acceleration-only, attitude/rate/direct-actuator 및 복합 mode flag 조합은 지원하지 않는다. 비지원 명령을 위치 명령으로 변환하지 않는다.

yaw NaN이면 **진입 시 유효한 현재 heading을 한 번** 저장한다. 이후 현재 heading이 변해도 추종하지 않는다. finite yaw 수신 후 다시 NaN이면 마지막 finite yaw를 유지한다. 진입 heading/XYZ가 유효하지 않으면 목표 준비 완료로 처리하지 않는다.

## 시간, 통신 두절, 잘못된 목표

heartbeat와 위치 목표 수명은 별개다.

- heartbeat는 로컬 Commander의 `COM_OF_LOSS_T`로 검사한다. 목표 생성기도 같은 timeout을 사용한다. 이 로컬 코드에서 별도의 1초 prestream 누적 검사는 찾지 못했다. 진입 전 heartbeat 송신을 허용하며, 통신 안정화를 위해 예제는 10 Hz로 송신한다.
- 목표는 **진입 시 캐시를 처음 적용할 때와 새 패킷을 받을 때만 1초 이내**인지 검사한다. timestamp=0, 너무 미래, 역순/중복 timestamp, 모드 이탈·Disarm·EKF reset 이전 샘플은 거부한다.
- 한 번 적용된 목표는 heartbeat가 계속 유효하면 시간 제한 없이 유지한다. 별도 위치 갱신 watchdog은 없다. 위치 메시지 1회 + heartbeat 지속을 60초 가상시간 테스트했다. AUTO 500 ms 조건은 AUTO에만 남겨 두었다.
- DDS 기본 deserializer는 timestamp 0이나 미래 시간을 수신 시각으로 보정한다. heartbeat와 위치 입력에만 엄격한 변환을 추가해 이런 입력이 새 메시지처럼 살아나지 않게 했다. 시간 동기화 오차는 미래 50 ms까지만 허용한다. ROS clock/agent time sync를 맞춰야 하며, timestamp를 0으로 두는 송신기는 사용할 수 없다.
- 진입 후 유효한 목표가 없으면 유효한 진입 위치를 고정한다. 잘못된 새 목표가 오면 그 시점의 현재 XYZ를 한 번 고정하고 FF=0으로 제어한다. 반복 오류가 현재 위치를 계속 따라가지는 않는다. yaw는 마지막 유효값을 유지하며 `[0,0,0]`으로 대체하지 않는다. 새 정상 목표로 복구할 수 있다.
- heartbeat 두절/미지원 mode flag는 Commander의 기존 Offboard loss 경로로 처리한다. 목표 생성기도 현재 XYZ를 한 번 고정하고 재진입 필요 상태를 유지한다. heartbeat 복구만으로 이전 목표를 다시 활성화하지 않는다.
- 이미 켜진 failsafe는 명시적인 모드 요청 또는 Disarm으로 해제하도록 Offboard fallback 조건을 변경했다. failure가 실제로 남아 있으면 제거하지 않는다. 모드 요청에 의해 failure가 해소되는 경우 같은 Commander update에서 해제하도록 공통 framework의 재검사도 추가했다. Land 요청을 두 번 보낼 필요가 없게 한 변경이며 기존 framework 테스트 4개도 통과했다.
- 상태/계산 자체가 유효하지 않아 내부 제어를 수행할 수 없으면 마지막 힘을 재발행하지 않고 출력 벡터를 0으로 만들며 실패를 보고한다. 이것은 **호버 보장 fallback이 아니다**. 일반적인 외부 명령 오류는 앞단의 유한한 위치 hold로 처리하고, 실제 상태 상실의 모드 처리는 Commander가 담당한다.

`COM_OBL_RC_ACT`의 기존 선택은 그대로다: 0 Position, 1 Altitude, 2 Stabilized, 3 RTL, 4 Land, 5 Hold, 6 Terminate, 7 Disarm. 더 심각한 failsafe와 모드 필요 조건도 그대로 적용된다. `COM_RC_OVERRIDE` 기본 1은 AUTO override만 켠 상태이며 bit 1(값 2)이 Offboard stick override다. 명시적인 RC/QGC 모드 스위치는 별도다. override를 이번에 자동 활성화하지 않았다.

## 제어권, Arm, 좌표 reset, 이륙/착륙

| 상태/전환 | 최종 목표의 소유자와 동작 |
|---|---|
| POSCTL | 기존 ManualPositionReference, RC 속도 입력 → 독립 XY/Z Move/Brake/Hold |
| OFFBOARD | DDS alias에서 검증된 XYZ/yaw, 모든 외부 FF=0 |
| AUTO_MISSION/TAKEOFF/LAND/RTL/HOLD 등 | 기존 FlightModeManager 공유 trajectory + 기존 AUTO 변환/500 ms freshness |
| Altitude 등 legacy 모드 | 기존 역할 유지; Offboard 목표는 사용하지 않음 |
| Offboard → POSCTL | RC generator가 현재 위치·잔여 속도에서 초기화/제동. 과거 RC 목표를 복원하지 않음 |
| Offboard → Land/RTL/AUTO | 외부 reference 무효화, 새 모드의 목표 사용. ROS publisher 지속 송신도 AUTO 토픽을 덮어쓰지 못함 |
| Disarm | 적용된 Offboard 목표 제거. 다음 Arm에는 Disarm 이후의 새로운 유효 입력 필요 |
| 통신 복구 | 자동 Arm/Offboard 재진입 없음. 명시적인 모드 선택과 새 유효 목표 필요 |

FlightModeManager는 통상 OFFBOARD에서 FlightTask None을 선택하고 활동 중인 task가 있을 때만 공유 trajectory를 발행한다. ROS 입력을 별도 alias에 저장하므로 전환 중 이전 AUTO 샘플이나 FlightModeManager의 다른 producer를 외부 명령으로 오인하지 않는다. AUTO 최종 목표 선택 본문과 `updateAutoSetpoint()`는 작업 시작 로컬본과 동일하다.

`offboard_trajectory_setpoint`는 출처를 DDS ingress로 분리하기 위한 uORB alias다. ROS 이름은 여전히 `/fmu/in/trajectory_setpoint`이며 ROS 타입/직렬화 필드에는 변화가 없다. `/fmu/out/trajectory_setpoint`는 기존 공유/onboard 출력이고 DDS 입력 echo가 아니다. MAVLink 위치 setpoint는 기존 shared 토픽을 쓰므로 이번 DDS 전용 Offboard 입력으로 지원하지 않는다. MAVLink/다른 ROS publisher를 동시에 명령원으로 운용하지 않는다. uORB alias는 인증 장치가 아니며 동일 DDS 입력의 여러 publisher를 식별하지 못한다. 기존 `/fmu/in/goto_setpoint`, custom/servo/direct actuator 입력의 독립 동작까지 차단하는 변경은 아니다.

EKF XY/Z/heading reset은 보관된 목표에 delta를 **한 번** 더해 동일 물리 위치/방향을 유지한다. heading reset은 yaw에만 더하며 XYZ를 회전하지 않는다. reset 이전 캐시/지연 메시지는 적용하지 않는다. 이후 새 메시지는 **새 local frame 기준**으로 받아 보정을 다시 더하지 않는다. ROS 송신자는 `vehicle_local_position`의 reset counter/delta를 관찰해 자기 목표도 새 좌표계로 바꿔야 한다. TrajectorySetpoint에는 frame epoch가 없어, 옛 좌표를 새 timestamp로 계속 송신하는 오류까지 펌웨어가 판별할 수는 없다.

Arm 상태이고 유효하게 적용된 목표가 현재 z보다 0.05 m 이상 위에 있을 때만 Offboard takeoff intent를 만든다. 기존 `TakeoffHandling`의 spoolup/ramp를 통과하며 단순 모드 진입/heartbeat/현재 높이 목표만으로 이륙 intent를 만들지 않는다. 출력 상승 속도는 기존 ramp와 제한을 따른다. 이미 flight 상태라면 기존 비행 속도 제한을 쓴다.

`VehicleCommand::VEHICLE_CMD_NAV_LAND`(21)는 기존 Commander에서 AUTO_LAND 변경을 요청하고 성공 시 ACK ACCEPTED를 발행한다. 이때 AUTO_LAND가 목표를 소유한다. 입력 수신, ACK 수락, 실제 nav_state 전환은 서로 별도로 확인해야 한다. 새 비행 관리 노드, 자동 Arm/모드 변경/Disarm 시퀀스는 추가하지 않았다.

## 파라미터와 고정 정책

이번 작업에서 새 파라미터나 게인 변경은 없다. 아래 값은 **로컬 소스 기본값**이며 실제 기체 저장값은 별도로 확인한다.

| 설정 | 기본값 | 적용 범위 |
|---|---:|---|
| COM_OF_LOSS_T | 1.0 s | 기존 heartbeat timeout, Commander와 목표 생성기 공통 |
| COM_OBL_RC_ACT | 0 | 기존 Offboard loss 행동 선택 |
| COM_RC_OVERRIDE | 1 | AUTO/Offboard stick override bitmask |
| MPC_XY_VEL_MAX | 10.0 m/s | 기존 위치 오차 → 수평 속도 상한 |
| MPC_Z_VEL_MAX_UP / DN | 0.7 / 0.5 m/s | 기존 상승/하강 속도 상한 |
| MPC_TKO_SPEED | 1.5 m/s | 실제 takeoff ramp 목표는 상승 상한과의 최솟값 |
| MPC_TKO_RAMP_T | 3.0 s | 기존 takeoff ramp |
| COM_SPOOLUP_TIME | 1.0 s | 기존 Arm 후 spoolup |
| GOAL_ACCEPT_TIMEOUT (코드 상수) | 1.0 s | 새 패킷/진입 시 캐시의 age 검사만 적용 |
| 미래 timestamp 허용 (코드 상수) | 50 ms | ROS/PX4 시간 동기화 jitter |
| 이륙 intent 높이 차 (코드 상수) | 0.05 m | 유효 상승 목표 판별 |

기존 `PAL_RC_*` 높이/수직 속도 제한은 RC/legacy 범위이며 절대 좌표 Offboard에 덧씌우지 않는다. Offboard 최대 높이 제한을 새로 추가하지 않았고 기존 geofence/Commander 검사를 유지한다.

## 변경 파일

| 파일 | 이번 변경 이유 |
|---|---|
| `src/lib/palletrone/OffboardPositionPolicy.hpp` | 지원 필드/heartbeat/시간 변환 검증 공통화 |
| `src/modules/mc_pos_control/OffboardPositionReference.hpp` | DDS 위치 목표 캐시, hold, 모드/Arm/reset 상태 분리 |
| `src/modules/mc_pos_control/MulticopterPositionControl.cpp/.hpp`, `CMakeLists.txt` | Offboard 전용 입력·최종 목표 선택·takeoff·진단 연결 |
| `src/modules/mc_pos_control/PositionControl/PositionControl.cpp` | invalid input/계산 실패 시 과거 힘 출력 재사용 방지 |
| `src/modules/mc_pos_control/PositionControl/PositionControlTest.cpp` | 비영 힘 출력 뒤 invalid state/goal 회귀 검사 |
| `msg/TrajectorySetpoint.msg` | uORB alias 선언만 추가, ROS wire 필드 불변 |
| `src/modules/uxrce_dds_client/dds_topics.yaml` | trajectory input 추가, 기존 검증 출력 유지, 중복 GCS 출력 4개만 통합 |
| `src/modules/uxrce_dds_client/generate_dds_topics.py`, `dds_topics.h.em` | ROS 이름과 uORB 목적지 분리, 엄격한 Offboard timestamp 변환 |
| `src/modules/commander/HealthAndArmingChecks/checks/offboardCheck.cpp` | 지원하지 않는 Offboard 종류를 기존 mode requirement에서 거부 |
| `src/modules/commander/failsafe/failsafe.cpp`, `framework.cpp` | heartbeat 복구 후 명시적 재진입 및 한 번의 Land 전환 요청 처리 |
| `src/modules/logger/logged_topics.cpp` | DDS 원본 alias를 ULog에 50 ms 간격으로 기록 |
| `validation/palletrone_offboard_test.cpp`, `palletrone_offboard_failsafe_test.cpp`, `palletrone_dds_test.py`, `run_palletrone_offboard_tests.sh` | host 논리/실제 제어·failsafe/생성된 DDS 경로 검증 |
| `Tools/palletrone/offboard_position_example.py` | 명령/모드 자동화 없는 최소 입력 예제 |
| 이 문서 | 계약, 제약, 검증 결과 및 기체 확인 절차 |

`ManualPositionReference.hpp`, RC 파라미터, 기존 RC 시나리오/모드 테스트, allocator cpp/hpp, ControlMath는 이번에 바꾸지 않았다. 작업 시작본과 해시/내용으로 비교했다. 기존 build/CI 수정도 유지했다. 이전 RC 문서의 invalid-input 출력 및 DDS 변경 없음 설명은 그 작업 당시 기록이며, 이번 변경 이후에는 이 문서를 따른다.

## 실행한 검증

| 명령 | 결과와 범위 |
|---|---|
| `bash validation/run_palletrone_offboard_tests.sh` | Offboard/reference→실제 PositionControl/flags/takeoff 16개, 실제 Commander failsafe 7개(기존 4개 포함), DDS 실제 코드 생성 경로 3개 통과 |
| `bash validation/run_palletrone_manual_tests.sh` | RC 시나리오 11개, PositionControl/ControlMath/Takeoff/mode gtest 30개 통과 |
| `make px4_fmu-v6c_default` | 전체 타깃 빌드 성공, `.px4` 생성. 최종 FLASH 1,785,508 B / 1,966,080 B (90.82%) |
| `git diff --check` | 통과 |

Offboard 검증에는 절대 XYZ/yaw 전달, RC/custom 값이 미리 들어 있던 목표의 완전 대체, XY 힘 활성, 수평 변경 시 z 유지, yaw NaN/유효 yaw 전환, 잘못된 XYZ/FF 거부, 60초 heartbeat-only hold, 두절·복구·명시적 재진입, Land 이후 계속 송신, 잔여 속도를 가진 POSCTL 복귀, Disarm/재Arm, reset과 시간 경계, 이륙 ramp가 포함된다. Commander는 COM_OBL_RC_ACT 0..5에 대해 복구 후 latch/명시적 요청을 검사했다. 6/7(Terminate/Disarm)의 운용 동작은 별도 실기 검증하지 않았다.

host tests는 생성된 헤더를 사용해 실제 reference/PositionControl/Takeoff/ModeUtil/failsafe 코드를 실행한다. 전체 mc_pos_control 작업 큐, uORB 런타임, 실제 Commander VehicleCommand ACK 왕복, 실제 DDS/Agent/ROS 2 직렬화 왕복을 실행한 통합 테스트는 아니다. FlightModeManager/AUTO 동작은 원래 코드 보존과 모드 회귀 테스트로 확인했으며 Mission/Land 비행을 실행한 것이 아니다. SITL·실기 비행·프로펠러 제거 기체 검증은 모두 미실시다.

빌드 산출물: `build/px4_fmu-v6c_default/px4_fmu-v6c_default.px4`. 로컬 Git describe `v1.14.0-4-g2720b822dc`, `EKF2_SYMFORCE_GEN=OFF` 유지. 로그는 이번 세션의 `/tmp/palletrone-offboard-final-build.log`, `/tmp/palletrone-offboard-tests.log`, `/tmp/palletrone-offboard-rc-regression.log`에 있다.

## LattePanda px4_msgs 일치 조건

설치된 PX4 릴리스 이름만 맞추지 말고 **이 로컬 트리의 msg 필드/순서/타입/배열 길이**와 맞춰 빌드해야 한다. 최소 확인 목록:

- 송신: `OffboardControlMode`, `TrajectorySetpoint`, `VehicleCommand`.
- 수신: `VehicleCommandAck`, `VehicleStatus`, `VehicleControlMode`, `VehicleLocalPosition`, `VehicleLocalPositionSetpoint`.
- 함께 진단할 경우: `FailsafeFlags`, `TimesyncStatus`, `VehicleAttitude`, `VehicleAttitudeSetpoint`, `VehicleThrustSetpoint`, `VehicleTorqueSetpoint`, 기존 서보/custom 메시지.

이번 TrajectorySetpoint 변경은 `# TOPICS` alias뿐이고 직렬화 필드는 불변이다. `OffboardTrajectorySetpoint`라는 새 ROS 타입은 만들지 않는다. 로컬 OffboardControlMode에는 `thrust_and_torque`, `direct_actuator`도 있으므로 더 오래된 px4_msgs를 무조건 호환된다고 가정하면 안 된다. 기존 RC 진단 `MulticopterPositionControlStatus`는 DDS export가 아닌 ULog/NSH용이다.

## 프로펠러 제거 상태에서 할 확인과 비행 검증의 구분

아래는 사용자가 기체에서 수동으로 수행할 절차다. 이번 작업에서 실행하지 않았다. 안전 검사를 끄거나 유효성 플래그를 강제로 바꾸지 않는다.

1. 프로펠러 제거, Disarm 상태에서 버전·파라미터·메시지 일치 및 uXRCE 시간 동기화를 확인한다. 먼저 입력과 실제 local position/heading을 관찰한다.
2. 예제의 기본 실행은 dry run으로 ROS를 import하거나 graph를 만들지 않는다. XYZ는 **기체에서 읽은 local 값**으로 정한다. 아래 숫자는 dry-run 문법 확인용이며 실제 목표로 임의 사용하지 않는다.

   ```sh
   python3 Tools/palletrone/offboard_position_example.py --x 1 --y 2 --z -0.3
   ```

3. 수신 검증 시 사용자가 명시적으로 `--publish`를 추가한다. 예제는 heartbeat/position만 10 Hz 송신하며 Arm/모드/이륙/Land VehicleCommand를 발행하지 않는다. 단, 이미 Arm된 Offboard 기체에는 위치 명령이 실제 이동 의도가 된다. `--goal-delay 15 --goal-count 1`이면 heartbeat를 먼저 송신하고 15초 뒤 위치를 한 번만 송신한다. 위치를 받기 전에 명시적으로 Offboard를 선택했거나, 그 메시지 이후 1초 이내에 진입해야 그 목표가 적용된다. 이후 heartbeat만으로 hold가 유지되어야 한다. 위치 one-shot은 best-effort이므로 수신 성공을 listener로 확인한다.
4. Disarm 상태에서는 원본 alias 수신만 확인하며 적용된 flight 목표로 취급하지 않는다. Arm/모드 전환 시험이 필요하면 프로펠러 제거 및 유효한 상태에서 사용자가 RC/QGC로 직접 수행한다. 현재 위치 목표 → yaw NaN → finite yaw → 작은 XY 변화 순서로 입력과 최종 목표를 비교한다. 모터 출력이 가능해지는 Arm 시험은 단순 수신 시험과 분리한다.
5. publisher를 유지한 채 사용자가 POSCTL/Hold/Land를 선택해 nav_state와 목표 소유자가 바뀌는지 확인한다. Land의 명령 ACK 수락과 AUTO_LAND 진입을 각각 확인한다. POSCTL 복귀 시 현재 위치 기반 RC 제동/유지를 확인한다.
6. 입력 중단 후 COM_OF_LOSS_T와 실제 failsafe 행동을 비교한다. 재송신만으로 Offboard/Arm이 복구되지 않아야 한다. 명시적으로 재진입한 뒤 새 목표가 필요하다. NaN/Inf·비영 FF 입력은 원점 이동 없이 reject/hold가 되어야 한다. 상태가 유효하지 않아 전환이 거부되면 검사를 우회하지 않는다.

NSH의 다음 명령은 읽기 전용이다:

```sh
listener offboard_control_mode
listener trajectory_setpoint
listener offboard_trajectory_setpoint
listener vehicle_control_mode
listener vehicle_local_position_setpoint
listener vehicle_status
mc_pos_control status
listener vehicle_local_position
listener vehicle_command_ack
listener multicopter_position_control_status
listener takeoff_status
listener failsafe_flags
```

`trajectory_setpoint`는 onboard/AUTO 입력이다. **DDS 수신값을 보려면 새 alias listener를 사용한다.** `vehicle_local_position_setpoint`의 XYZ/yaw는 최종 위치 목표이고 vx/vy/vz는 FF에 위치 오차 보정이 더해진 값이므로 FF=0과 같을 필요가 없다. raw 입력 FF는 alias에서, 적용 FF는 `multicopter_position_control_status.active_velocity_ff`에서 확인한다. `mc_pos_control status`에는 Offboard 처리 결과, ready/accepted, 거부 누적 횟수와 heartbeat/적용 목표 timestamp가 나온다. 고주기 콘솔 출력은 추가하지 않았으며 오류 전환 경고는 최대 1 Hz다.

ULog에서는 alias·heartbeat, nav_state/arming_state, vehicle_control_mode flags, failsafe_flags, local 실제 위치/속도 및 reset counters, 최종 위치/속도, `multicopter_position_control_status`의 applied XYZ/FF·takeoff intent/ramp·controller success, attitude/body 힘·토크와 서보/모터 출력을 시간축으로 비교한다. alias는 20 Hz, 기존 heartbeat는 10 Hz 로그 간격이어서 그보다 빠른 모든 패킷을 보관하는 것은 아니다. body 힘/가속도 필드를 일반 PX4의 NED·정규화 추력으로 오해하지 않는다.

프로펠러 제거 시험은 수신·선택·전환과 계산된 출력까지만 확인한다. 상승/호버/제동/수평 힘, 서보 포화, 통신 두절 시 실제 동역학, EKF reset의 비행 중 영향은 별도의 Palletrone 실기 로그로 확인해야 한다. 일반 쿼드로터 SITL 결과로 대체할 수 없다.
