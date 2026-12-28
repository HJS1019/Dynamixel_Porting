# Palletrone 수동 Position 입력과 검증

2026-11-19 감도 변경: [새 브랜치 수정 목록과 적용 방법](palletrone_rc_response_changes.md). 아래 입력·설정 설명은 이 변경을 반영하며, 초기 작업의 원인 조사와 검증 이력은 해당 시점의 기록이다.

Pixhawk 6C의 커스텀 Palletrone 제어를 유지하면서 RC XYZ를 속도와 위치 궤적으로 처리한다. 검증 기준은 2026-11-04 작업 시작 시의 로컬 파일이며, GitHub 파일로 덮어쓰지 않았다. 적용 가능한 `AGENTS.md`는 발견되지 않았다. 작업 전 변경본은 `/tmp/palletrone-rc-baseline/`에 보관했다.

`ManualPositionReference.hpp`가 RC XYZ 목표의 단일 생성기다. Position에서 기존 `base_setpoint + manual_setpoint + custom_command_position`의 XYZ 성분은 사용하지 않는다. 수평 힘을 기체 기울임으로 대체하지 않았으며, 기존 PID 게인·질량·힘 변환·모터/서보 할당은 유지했다.

## 확인한 결함과 실기 가설

작업 시작 시에도 POSCTL과 기존 직접 위치 매핑은 `nav_state` 조건으로 서로 배타적이었다. 두 코드가 동시에 실행된다는 증거는 없다. 확인한 결함은 다음과 같다.

- 스틱에서 속도 피드포워드로 가는 경로에 가감속 제한이 없어 급입력이 속도 단계 입력을 만들었다.
- 스틱 해제 순간의 실제 위치를 바로 목표로 저장했다. 실제 속도가 남아 있으면 그 지점을 지나간 뒤 되돌아갈 수 있는 구조였다. Z도 동일했다.
- `landed`가 참이면 XY와 Z 목표를 매 주기 현재 위치로 다시 저장했다. 비행 중 landed 오판정이 고도 목표에 개입할 가능성이 있었다.
- Position의 상한은 1.5 m, 다른 수동 경로는 1.0 m였고 0.2 m/s 수직 설정이 중복되었다.
- 비Position 경로는 오래된 RC를 계속 사용하고 Disarm 중에도 Z 목표를 적분할 수 있었다. Position에서 Altitude로 나갈 때 이전 기준 위치가 다시 나타날 수 있었다.
- 목표 경로는 nav_state로 선택하지만 힘·자세 경로는 `flag_control_position_enabled`를 사용했다. 이 플래그가 거짓이면 XY 힘을 제거하고 스틱을 `roll=0.3*roll`, `pitch=-0.3*pitch` rad 자세 명령으로 변환했다. 지금은 Position nav_state 동안 이 자세 재해석을 막고, 플래그가 일치하지 않으면 RC 목표 생성을 중지한다. 실제 Altitude 진입은 기존 자세 조작을 유지한다.

빠른 스틱에서 관측한 현상이 위 결함 중 어느 것에 지배되는지는 비행 로그가 필요하다. 추가로 RC loss에 따른 commander 모드 변경, ROS 명령, 추종 오차 제한, landed 전환, takeoff ramp와 실제 속도를 비교해야 한다.

Z 목표가 그대로인데 고도가 변하는 경우는 별도 문제다. 현재 `PositionControl::_velocityControl()`은 NED 속도 오차를 현재 자세의 `R.transpose()`로 body로 변환한다. 따라서 roll/pitch가 있으면 수평 NED 오차의 body Z 성분이 생긴다. 이것 자체는 좌표 변환의 정상 결과이며, 실제 고도 변화의 증거는 아니다. body 축별 게인·포화와 실제 힘 구현까지 비교해야 한다. yaw만 적용하는 RC 속도 변환은 Z 성분을 만들지 않는다.

기존 힘 제어에는 다음 제약이 남아 있다. 이번 RC 수정에서 임의로 중력 보상이나 게인을 변경하지 않았다.

- 힘은 기존 `8 kg * body 가속도 명령`이며, 명시적인 중력 보상은 주석 처리되어 있다. 수직 적분 게인의 소스 기본값도 0이다. 기존 테스트로도 0오차·0속도·0적분이면 0 N임을 확인한다. 따라서 이 소스만으로 자유 비행의 호버 힘을 보장할 수 없다. 실제 탑재 파라미터, 무게추/지지 조건, 외부 힘·서보 구성을 확인해야 한다. 이번 변경은 중앙 스틱에서 Z PID/적분/오차 보정 출력을 0으로 강제하지 않는다.
- body XY 가속도는 각 축 ±3 m/s²로 고정 제한되고 Z는 `MPC_Z_ACC_MAX_UP`으로 제한된다. `_lim_acc_horizontal`은 현재 커스텀 힘 함수의 XY 제한에 쓰이지 않는다.
- thrust min/max를 검사한 후 `vel_error(2)`만 바꾸는 코드는 이미 적분과 힘 계산이 끝난 뒤라 이 주기의 anti-windup으로 작동하지 않는다. 정규화 추력 파라미터와 N 단위 커스텀 힘의 의미도 다르다. 새 정규화 추력 제어기로 교체하지 않았다.
- allocator는 서보 각도의 sin/cos를 포함한 행렬을 의사역행렬로 풀고 모터별 힘을 0.5–55 N, 최종 모터 명령을 0–0.85로 제한한다. 수평 이동에서 서보가 바뀌면 수직 힘 성분과 포화 여유도 달라질 수 있다.
- 비행 중 landed가 참으로 바뀌면 기존 Takeoff 상태기가 상승 속도 제한을 바꿀 수 있다. 이번 수정은 landed만으로 Z 유지 목표를 다시 저장하지 않지만, 이 기존 출력 제한 경로는 별도로 로그에서 확인해야 한다.

## 실제 입력과 출력 경로

`input_rc → rc_update → manual_control_input → ManualControlSelector → manual_control_setpoint → mc_pos_control` 순서다. 선택기의 `COM_RC_IN_MODE`는 RC/MAVLink 입력 선택을 담당한다. 이 수정은 선택 결과를 그대로 사용하며 RC 전용 새 노드를 추가하지 않는다.

이 저장소의 `ManualControlSetpoint.msg`는 pitch 전방 양수, roll 우측 양수, throttle 위쪽 양수이며 모든 스틱 범위는 [-1,1], throttle 중앙은 0이다. NED 상승은 `-throttle`이다. `valid`, `timestamp_sample != 0`, 미래 timestamp 아님, `COM_RC_LOSS_T` 미만, XYZ 유한값을 함께 검사한다. 발행 timestamp만 갱신되어도 오래된 원본 샘플을 되살리지 않는다. yaw는 유효한 샘플일 때만 기존 오프셋을 갱신하고 입력 손실 때 마지막 yaw 오프셋을 유지한다.

Position에서는 `max(PAL_RC_DZ, MPC_HOLD_DZ)` deadzone 이후 남은 스틱 범위를 재정규화하고, XY 각 축에 기존 `MPC_XY_MAN_EXPO` 곡선을 적용한다. 그 뒤 XY 벡터를 단위원으로 제한하고 속도로 스케일한다. 수평 최대 속도는 `min(PAL_RC_VXY, MPC_VEL_MANUAL, MPC_XY_VEL_MAX)`이며 기본값은 2 m/s다. 현재 yaw ψ로 `vN = cosψ*vForward - sinψ*vRight`, `vE = sinψ*vForward + cosψ*vRight`를 계산한다. 전방 1 m/s, yaw 30°이면 N/E = 0.866/0.5 m/s이다. 저장된 위치 목표는 회전시키지 않는다.

`RC 속도 → 가감속 제한된 local NED 속도 FF → 사다리꼴 적분한 local 위치 → 위치 P/D + FF → 수동 속도 벡터 제한 및 최종 속도 가감속 제한 → body 속도 PID → body 힘 → vehicle_attitude_setpoint.thrust_body → mc_att_control → vehicle_rates_setpoint.thrust_body → mc_rate_control → vehicle_thrust_setpoint → 커스텀 allocator/외부 서보 경로` 순서다.

Position의 roll/pitch 자세 목표는 기존처럼 0이다. yaw는 `base yaw + RC yaw offset + custom position yaw offset` 방식을 유지한다. allocator는 모터에 torque XYZ와 body Fz를 사용하며, body Fx/Fy는 기존 DDS 출력 및 외부 서보 제어와 함께 해석해야 한다. 이 저장소에서 `/fmu/in/servo_angle`, `/fmu/in/actuator_servos` 수신 경로를 확인했지만, 현재 실행 중인 외부 ROS 서보 노드의 동작은 확인하지 않았다.

주의: 이 커스텀 저장소의 `vehicle_local_position_setpoint.acceleration/thrust`는 일반 PX4 메시지 설명과 달리 body 가속도/힘이다. 위치와 속도는 local NED이다. body Fz 하나만을 NED 수직 힘으로 해석하면 안 된다.

## 상태와 모드 선택

XY와 Z는 각각 `Disabled=0`, `Move=1`, `Brake=2`, `Hold=3` 상태와 별도의 정지 판정 시간을 갖는다. XY 스틱·XY 상태 전환 코드에서 Z 위치, 속도 또는 정지 타이머를 쓰지 않는다. 입력이 중앙이거나 무효가 되면 해당 축만 Brake로 전환한다.

Brake에서는 목표 속도를 0으로 감속시키고 그 속도로 내부 위치 궤적을 계속 적분한다. 해당 축의 위치 P 항만 잠시 제외해 해제 위치나 앞서 쌓인 고도로 되돌아가지 않게 한다. 속도 PID와 적분은 유지한다. FF가 0이고 실제 속도가 `PAL_RC_STOP` 이하인 상태가 0.3 s 지속되면 현재 위치를 한 번 저장하고 Hold로 전환한다. Hold 중 외란이 생겨도 목표를 현재 위치로 계속 갱신하지 않는다. 제동 중 재입력하면 해당 축만 한 번 현재 위치에 정렬한다.

목표 적분과 FF는 일반 Move/Brake 갱신에서 같은 궤적이다. 초기화, EKF 보정, 제동 중 재입력, 정지 후 Hold 포착은 명시적인 좌표 정렬 사건이다. 이때의 위치 보정 변화가 속도 단계 입력을 만들지 않도록 최종 수동 속도 명령도 가감속 제한한다.

| 선택 조건 | XYZ 목표 소스 | 전환 및 ROS 처리 |
|---|---|---|
| POSCTL | 단일 RC reference | manual/position/altitude 제어 플래그와 최신 local 상태를 함께 요구. custom XYZ position/velocity는 더하지 않음 |
| AUTO Mission/Takeoff/Hold/Land 및 기존 auto 분류 | 기존 trajectory_setpoint | 기존 모드 진입 시각, 500 ms freshness, AUTO LAND 속도 적분 로직 유지 |
| Altitude 등 나머지 기존 경로 | legacy base + 수동/ROS offset | 모드 진입 때 현재 위치로 base를 정렬. RC Z 적분 갱신 유지. 해당 모드 진입 이후의 새 ROS velocity만 받으며 500 ms 후 중단 |

Position/AUTO에서 들어온 ROS XYZ position 값은 저장될 수 있지만 Position XYZ에는 사용하지 않는다. legacy 진입 때 저장된 position offset을 base에서 빼서 과거 목표가 재등장하지 않게 한다. 이후 legacy 모드의 새 position offset은 의도대로 적용된다. ROS position은 기존의 유지형 오프셋이며 velocity는 스트림이다. custom velocity의 yaw 성분은 기존 위치 제어 코드에서도 사용하지 않는다. `custom_control_mode`가 RC XYZ 소스 선택을 대신하지 않는다.

Disarm에서는 RC 목표를 적분하지 않는다. Arm 때 유효한 Z를 고도 기준으로 저장하고, Position 진입/재진입 때 유효한 위치·속도로 초기화한다. XY와 Z 상태의 유효성은 독립적으로 검사한다. 잘못된 XY/yaw 때문에 정상 Z reference가 초기화되지 않는다. 모드 또는 필수 제어 플래그 이탈은 reference를 비활성화한다. 새로운 유효 상태 없이 이전 RC 목표 적분을 재개하지 않는다.

EKF XY/Z reset은 저장된 목표와 arm 높이·상하 경계에 같은 delta를 더한다. heading reset은 yaw 기준만 보정하며 XY 위치를 회전시키지 않는다. EKF 속도 reset은 reference FF에 그대로 더하지 않는다. 실제 속도를 다시 읽어 제동/정지 여부를 판단한다. 유효하지 않은 reset delta는 해당 축을 비활성화하고 다음 유효 상태에서 다시 초기화한다.

## 설정

아래 값은 **이 저장소의 소스 기본값**이다. 실제 기체에 저장된 값은 읽거나 변경하지 않았다. `SYS_VEHICLE_RESP`, `MPC_XY_VEL_ALL`, `MPC_Z_VEL_ALL`에 따른 기존 파생 파라미터 갱신은 그대로다.

| 파라미터 | 단위 | 기본값 | 적용 |
|---|---|---:|---|
| PAL_RC_VXY | m/s | 2 | Palletrone Position 수평 속도 상한, 위치 피드백을 포함한 속도에도 적용 |
| MPC_VEL_MANUAL | m/s | 10 | 위 수동 최대 속도의 추가 상한 |
| MPC_XY_VEL_MAX | m/s | 10 | 위 수동 최대 속도의 추가 상한 |
| MPC_VEL_MAN_BACK / SIDE | m/s | -1 / -1 | 음수이면 수동 최대 속도 사용, 별도 설정이면 후방/우측 속도 축소 |
| MPC_ACC_HOR_MAX | m/s² | 15 | RC XY FF와 최종 XY 속도 벡터의 가감속 제한 |
| MPC_ACC_UP_MAX / DOWN_MAX | m/s² | 15 / 15 | RC Z FF와 최종 Z 속도의 상승/하강 방향 가속도 제한 |
| PAL_RC_DZ | 정규화 스틱 | 0.2 | Position XYZ 및 legacy Z 중앙 데드존, 이륙 의도에도 동일 적용 |
| MPC_HOLD_DZ | 정규화 스틱 | 0.1 | PAL_RC_DZ와 비교해 큰 값을 사용 |
| MPC_XY_MAN_EXPO | 비율 | 0.6 | XY 데드존 이후 선형/3차 곡선 혼합. 0=선형, 1=3차. Z에는 적용하지 않음 |
| MPC_XY_ERR_MAX | m | 2 | 이동 중 목표가 실제 위치보다 앞서는 거리 제한을 위한 감속 |
| MPC_Z_VEL_MAX_UP / DN | m/s | 0.7 / 0.5 | PAL_RC_VZ에 추가 적용되는 상승/하강 상한 |
| COM_RC_LOSS_T | s | 0.5 | RC 원본 샘플 유효기간, 만료 시 Brake |
| PAL_RC_HGT (신규) | m | 1.5 | Position에서 Arm 높이 기준 상승 경계. Position 진입 때 적용 |
| PAL_RC_VZ (신규) | m/s | 0.2 | 수동 상승/하강 속도. Position에서 FF와 위치 보정을 합친 속도에도 적용 |
| PAL_RC_STOP (신규) | m/s | 0.05 | XY 실제 속도 크기와 Z 실제 속도의 독립적인 정지 판정 |

기존 `MPC_HOLD_MAX_XY/Z`는 다른 FlightTask 모드에 한정된 파라미터이며 기본값이 0.8/0.6 m/s다. 특히 Z 값은 이 기체의 0.2 m/s 수동 명령보다 크다. 그 의미나 기본값을 바꾸는 대신 별도 `PAL_RC_STOP`으로 실제 정지 판정을 명시했다.

`MPC_TKO_SPEED`(기본 1.5 m/s, 기존 코드에서 상승 최대 속도로 제한), `MPC_TKO_RAMP_T`(3 s), `COM_SPOOLUP_TIME`(1 s)의 기존 Takeoff 제한을 유지한다. Position 이륙 의도는 유효한 상승 스틱에서 직접 얻는다. 다른 FlightTask의 오래된 want_takeoff로 RC 이륙을 시작하지 않는다. AUTO의 이륙 의도 식은 그대로다.

`PAL_RC_HGT`는 목적지가 아니다. 위 스틱을 유지할 때만 그 경계 방향으로 움직이고 중앙 복귀 시에는 유한한 제동 거리만 남는다. 기존 arm 높이 하강 경계도 보존한다. 경계 밖에서 Position에 진입하면 현재 높이를 허용 경계로 확장해 즉시 되돌리지 않는다. 경계는 reference 명령에 대한 제한이며, 이미 가진 실제 속도·외란에 의한 물리적 초과를 보장해서 막는 geofence는 아니다. 진입 속도가 설정 속도보다 크면 측정 속도에서 연속적으로 감속한다.

Z 추종 오차 범위는 기존 0.5 m를 유지했다. XY/Z 모두 목표 위치만 잘라 FF와 모순시키는 대신, 남은 거리와 제동 거리로 궤적 속도를 줄인다. 다음 갱신 주기 지연을 위해 최대 허용 dt=0.1 s를 예약한다. 비행 루프의 실제 dt 제한은 기존 0.002–0.04 s다. 외란으로 실제 위치가 반대로 이동하면 추종 오차가 일시적으로 범위를 넘을 수 있지만 목표를 뒤로 순간 이동시키지 않고 추가 전진 적분을 감속한다.

legacy 수동/Altitude에도 같은 PAL_RC_HGT/PAL_RC_VZ 및 `max(PAL_RC_DZ, MPC_HOLD_DZ)` 설정을 사용한다. 따라서 기존 legacy 1.0 m 상수는 1.5 m 기본 설정으로 통일되며, 0.4 임계값의 정속 Z 적분은 공통 deadzone 이후 비례 속도 적분으로 바뀐다. legacy 높이는 mode-entry base에 대한 RC offset 범위이며 ROS position offset에는 이 제한을 적용하지 않는다. AUTO/Offboard에는 새 PAL 입력 파라미터를 적용하지 않는다. `MPC_POS_MODE`/jerk 알고리즘을 선택하는 표준 FlightTask를 이 커스텀 경로에 추가하지 않았다. 2026-11-19부터 기존 XY expo 함수를 사용하며 게인·가감속·수직 최대 속도를 재튜닝하지 않았다.

## 초기 RC 수정 당시 검증 결과와 재현 (2026-11-04)

저장소 루트에서 실행한다.

```sh
bash validation/run_palletrone_manual_tests.sh
make px4_fmu-v6c_default
```

첫 명령은 g++, 설치된 GoogleTest 및 기존 firmware build의 생성된 메시지 헤더를 사용한다. 테스트 실행물은 `/tmp/palletrone-manual-tests/`에 둔다. uORB runtime, 실제 기체 또는 외부 ROS 노드를 실행하지 않는다.

- reference 시나리오 11개 통과: yaw 0/30/90°, 전방/우측, 지속 이동, 가감속, 대각선, 잔여 속도 제동, 정지 후 외란, XY/Z 동시 입력과 독립 해제, 상한 전 Z 해제, 경계, Arm/Disarm/재Arm, 모드, landed, RC 무효/중단/복구, EKF reset, invalid state, 2–40 ms 가변 dt와 급반전.
- GoogleTest 29개 통과: PositionControl 13, ControlMath 9, Takeoff 5, 실제 commander 모드 플래그 2. 신규 검사는 제동 중 Z 힘 유지, 상승 중 제동력, 수동 최종 속도 제한, AUTO 복귀 시 기존 제어 복원, NED와 body Z 구분을 포함한다.
- AUTO 분류·trajectory 유효성·updateAutoSetpoint 함수 및 Mission/Takeoff/Hold/Land 최종 분기를 작업 전 로컬본과 비교해 동일함을 확인했다. 전체 `Run()`을 uORB로 재생하는 통합 테스트나 실기 AUTO 비행 검증은 수행하지 않았다.
- 최종 `make px4_fmu-v6c_default` 성공. `.elf`, `.bin`, `.px4` 생성. FLASH 1,782,164 B / 1,920 KiB (90.65%). 전체 펌웨어 빌드 결과이며, 실기 비행 검증 결과는 아니다.
- Git 버전 `v1.14.0-4-g2720b822dc`, 기존 `EKF2_SYMFORCE_GEN=OFF` 보존. 재구성 중 SymForce 탐색 메시지가 있었지만 최종 빌드 실패 원인은 아니었다. 개발 중 발견한 새 코드의 컴파일 오류는 모두 수정했다.
- 수정 파일의 `git diff --check` 통과. 전체 diff에 남은 DDS YAML의 기존 공백 경고는 사용자 변경이므로 보존했다. allocator/DDS 사용자 diff가 작업 전과 동일함을 확인했다.

수정 파일은 `MulticopterPositionControl.cpp/.hpp`, `ManualPositionReference.hpp`, `PositionControl.cpp/.hpp/PositionControlTest.cpp`, `palletrone_manual_params.c`, 모듈 `CMakeLists.txt`, `MulticopterPositionControlStatus.msg`, `logger/logged_topics.cpp`, `validation/palletrone_*test.cpp`, `validation/run_palletrone_manual_tests.sh` 및 이 문서다. `ControlMath.cpp`, `Takeoff.cpp`, commander, 힘·자세·서보 할당 구현은 변경하지 않았다.

## 로그로 확인하는 방법

고주기 콘솔 출력을 추가하지 않았다. 기존 `multicopter_position_control_status`에 RC validity/sample timestamp, manual 경로 선택, 독립 XY/Z phase, arm Z, 최종 입력 위치와 속도 FF를 추가하고 20 Hz로 발행·기록한다. 이 메시지는 현재 DDS export 목록에 없으므로 ROS 메시지 경로를 새로 추가하지 않았다.

| 비교할 상태 | uORB/ULog |
|---|---|
| 원본 축, 중앙, sample age, 입력 소스 | manual_control_setpoint (50 Hz), input_rc |
| 모드/제어 경로 변경 | vehicle_status.nav_state, vehicle_control_mode의 manual/position/altitude/armed/source_id |
| 지면·이륙 판정 | vehicle_land_detected, takeoff_status, multicopter_position_control_status의 ramp/limit |
| 실제 NED 위치·속도와 EKF reset | vehicle_local_position (20 Hz), xy/z/vxy/vz/heading reset counter와 delta |
| XY/Z 입력·제동·유지와 적분 목표 | multicopter_position_control_status.rc_xy_phase/rc_z_phase/active_position/active_velocity_ff |
| PID 보정 이후 속도와 body 출력 | vehicle_local_position_setpoint (20 Hz), vehicle_attitude_setpoint, vehicle_thrust_setpoint, vehicle_torque_setpoint |
| 기존 ROS 오프셋 및 모터·서보 | custom_command_position_mode, custom_command_velocity_mode, servo_angle, thrust_command (각 최대 20 Hz), actuator_motors/actuator_servos |

XY 입력 시 `active_position[2]` 또는 `active_velocity_ff[2]`가 바뀌면 먼저 Z 스틱 중앙, RC timestamp, z_phase, nav_state/flags, landed, EKF delta를 확인한다. Position에서는 custom XYZ가 이 값에 더해지지 않는다. 같은 초기 상태·같은 Z 입력/실제 Z 상태라면 XY 입력만 바꿔도 Z reference는 같아야 한다.

그 두 값이 일정한데 실제 z/vz가 변하면 PID 이후 `vz`, attitude roll/pitch, body 힘, servo_angle, 모터 포화를 함께 본다. body force를 해당 시점 자세로 NED로 변환한 결과와 비교한다. 포화 또는 호버 보상 부재를 목표값 변경으로 숨기지 않는다. 기존 상태 유효성 검사 실패 때는 controller_update_success/failsafe_update_success도 확인한다. 기존 제어기는 invalid input 시 이전 출력을 보유할 수 있으므로 그 구간을 정상 제어 결과로 해석하지 않는다.

프로펠러를 제거한 입력·모드 검증은 RC 축 부호, 중앙, 유효성, commander 플래그, 경로 선택, ROS XYZ 배제, Disarm 중 비적분 확인에 사용한다. 지상에서 landed가 참이면 XY 이동을 억제하므로 이를 공중 제동 검증으로 간주하지 않는다. 실제 위치·속도 추종, 정지 거리, 호버 힘, 서보/모터 포화는 별도의 통제된 실기 검증이 필요하다. 실기에서는 낮은 시험 속도에서 짧은 XY/Z 입력과 해제, 잔여 속도, 정지 후 외란, 상한 전에 Z 해제, XY/Z 독립 해제를 순서대로 기록한다. 실제 설정값을 먼저 기록해 소스 기본값과 혼동하지 않는다.

초기 RC 수정 작업(2026-11-04)은 커밋·push·remote 변경·업로드·Arm·모드 전환·모터 명령을 수행하지 않았다. build/install/log를 삭제하거나 정리하지 않았으며 일반 쿼드로터 SITL을 Palletrone 검증으로 사용하지 않았다. 이후 2026-11-19에는 사용자 요청으로 기존 변경을 보존하는 새 브랜치와 이번 감도 변경 커밋을 만들었다. 게시 내용은 [수정 목록](palletrone_rc_response_changes.md)에 정리했다.
