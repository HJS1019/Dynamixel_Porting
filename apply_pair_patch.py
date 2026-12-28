#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
다이나믹셀 쌍(pair) 구동 패치 자동 적용 스크립트 (v2)

하는 일
  src/drivers/dynamixel/dynamixel.hpp  7곳
  src/drivers/dynamixel/dynamixel.cpp  11곳
  을 정확히 한 번씩 치환한다.

안전장치
  - 치환할 원본 문자열이 파일에 "정확히 1번" 나오지 않으면 그 항목은 실패로 기록
  - 하나라도 실패하면 아무것도 쓰지 않고 종료 (전부 적용 or 전무)
  - 쓰기 전에 .bak 백업 생성
  - 이미 적용된 파일에 다시 돌리면 "이미 적용됨"으로 감지하고 건너뜀

사용법
  cd ~/Desktop/Dynamixel_Porting
  python3 apply_pair_patch.py            # 적용
  python3 apply_pair_patch.py --dry-run  # 검사만 (파일 안 건드림)
  python3 apply_pair_patch.py --revert   # .bak 에서 원복
"""

import os
import shutil
import sys

HPP = "src/drivers/dynamixel/dynamixel.hpp"
CPP = "src/drivers/dynamixel/dynamixel.cpp"

# ============================================================
#  dynamixel.hpp  (7곳)
# ============================================================
HPP_EDITS = [

("H-1 생성자 시그니처",
"""	Dynamixel(const char *port, int baudrate, RunMode run_mode, WireMode wire_mode,
		  uint8_t first_servo_id, uint8_t active_servo_count, unsigned feedback_rate_hz);""",
"""	Dynamixel(const char *port, int baudrate, RunMode run_mode, WireMode wire_mode,
		  uint8_t first_servo_id, uint8_t active_servo_count, unsigned feedback_rate_hz,
		  uint8_t servos_per_axis, uint8_t secondary_start_id);"""),

("H-2 PendingCommand.expect_status",
"""		uint16_t model_number{0};  // ping 결과
		uint8_t  firmware{0};      // ping 결과
	};""",
"""		uint16_t model_number{0};  // ping 결과
		uint8_t  firmware{0};      // ping 결과
		bool     expect_status{true};  // false면 status packet을 기다리지 않음
	};"""),

("H-3 writeRegister 선언",
"""	bool writeRegister(uint8_t id, uint16_t addr, uint32_t value, uint8_t len);""",
"""	bool writeRegister(uint8_t id, uint16_t addr, uint32_t value, uint8_t len, bool expect_status = true);"""),

("H-4a writeRegisterUnlocked 선언",
"""	bool writeRegisterUnlocked(uint8_t id, uint16_t addr, uint32_t value, uint8_t len);""",
"""	bool writeRegisterUnlocked(uint8_t id, uint16_t addr, uint32_t value, uint8_t len, bool expect_status = true);"""),

("H-4b enableTorque 선언 + isSecondaryWriteId",
"""	bool enableTorque(uint8_t id, bool enable);""",
"""	bool enableTorque(uint8_t id, bool enable, bool expect_status = true);
	bool isSecondaryWriteId(uint8_t id) const;   // 응답이 오지 않는 쓰기 ID인지 판정"""),

("H-5 Control Table 주소",
"""	// X-series 공통 control table 주소 (모델 다르면 값 확인 필요)
	static constexpr uint16_t ADDR_TORQUE_ENABLE   = 64;
	static constexpr uint16_t ADDR_GOAL_POSITION   = 116;
	static constexpr uint16_t ADDR_PRESENT_POSITION = 132;""",
"""	// X-series 공통 control table 주소 (XL330 / XC330 동일)
	// --- EEPROM : 토크 OFF 상태에서만 쓰기 가능 + Secondary ID로는 쓸 수 없음 ---
	static constexpr uint16_t ADDR_DRIVE_MODE      = 10;  // bit0: 0=정방향, 1=역방향
	static constexpr uint16_t ADDR_SECONDARY_ID    = 12;  // 0~252 활성, 253~255 비활성(기본 255)
	static constexpr uint16_t ADDR_HOMING_OFFSET   = 20;  // 4바이트 부호있음, 영점 보정 [pulse]
	static constexpr uint16_t ADDR_CURRENT_LIMIT   = 38;  // 2바이트 [mA], 쌍이 싸울 때 안전장치
	// --- RAM : Secondary ID로 쓰기 가능 ---
	static constexpr uint16_t ADDR_TORQUE_ENABLE   = 64;
	static constexpr uint16_t ADDR_STATUS_RETURN   = 68;  // 2=전부응답(기본), 1=READ만 응답
	static constexpr uint16_t ADDR_GOAL_POSITION   = 116;
	static constexpr uint16_t ADDR_PRESENT_CURRENT = 126; // 2바이트 부호있음 [mA], 싸움 감지용
	static constexpr uint16_t ADDR_PRESENT_POSITION = 132;"""),

("H-6 개수 상수 + 센티넬",
"""	static constexpr unsigned MAX_SERVOS = 4;
	static constexpr size_t PORT_NAME_MAX = 32;""",
"""	static constexpr unsigned MAX_SERVOS = 4;              // 축(axis) 최대 개수 — 의미 그대로 유지
	static constexpr unsigned MAX_SERVOS_PER_AXIS = 2;     // 축당 물리 서보 최대 개수
	static constexpr unsigned MAX_PHYSICAL_SERVOS = MAX_SERVOS * MAX_SERVOS_PER_AXIS;  // = 8
	// 253~255는 다이나믹셀이 'Secondary ID 비활성'으로 쓰는 값이다.
	// 드라이버도 같은 규약: 이 값 이상이면 '쌍의 대표 기본 ID를 쓰기 주소로 쓴다'(방식 2)
	static constexpr uint8_t SECONDARY_ID_DISABLED = 253;
	static constexpr size_t PORT_NAME_MAX = 32;"""),

("H-7 멤버 ID 테이블",
"""	uint8_t _servo_ids[MAX_SERVOS] {1, 2, 3, 4};
	uint8_t _active_servo_count{1};""",
"""	// ---- 축 ↔ 물리 서보 ID 테이블 ----
	//  _servo_ids[i]   : 축 i의 "읽기" ID = 그 쌍의 대표(기본 ID) 1개
	//  _write_ids[i]   : 축 i의 "쓰기" ID = Secondary ID(방식1) 또는 대표 기본 ID(방식2)
	//  _physical_ids[] : 버스에 달린 모든 서보의 기본 ID (ping / EEPROM 설정용)
	uint8_t _servo_ids[MAX_SERVOS] {1, 2, 3, 4};
	uint8_t _write_ids[MAX_SERVOS] {1, 2, 3, 4};
	uint8_t _physical_ids[MAX_PHYSICAL_SERVOS] {1, 2, 3, 4, 5, 6, 7, 8};
	uint8_t _physical_servo_count{1};
	uint8_t _servos_per_axis{1};         // 1 = 기존 동작, 2 = 쌍 모드
	uint8_t _secondary_start_id{255};    // >=253 이면 Secondary 미사용(방식 2)
	uint8_t _active_servo_count{1};      // = 축 개수"""),
]

# ============================================================
#  dynamixel.cpp  (11곳)
# ============================================================
CPP_EDITS = [

("C-1 생성자 ID 테이블 구성",
"""Dynamixel::Dynamixel(const char *port, int baudrate, RunMode run_mode, WireMode wire_mode,
		     uint8_t first_servo_id, uint8_t active_servo_count, unsigned feedback_rate_hz) :
	ModuleParams(nullptr),
	_baudrate(baudrate),
	_run_mode(run_mode),
	_wire_mode(wire_mode),
	_active_servo_count(active_servo_count)
{
	strncpy(_port, port, sizeof(_port) - 1);

	for (unsigned i = 0; i < MAX_SERVOS; ++i) {
		_servo_ids[i] = first_servo_id + i;
	}""",
"""Dynamixel::Dynamixel(const char *port, int baudrate, RunMode run_mode, WireMode wire_mode,
		     uint8_t first_servo_id, uint8_t active_servo_count, unsigned feedback_rate_hz,
		     uint8_t servos_per_axis, uint8_t secondary_start_id) :
	ModuleParams(nullptr),
	_baudrate(baudrate),
	_run_mode(run_mode),
	_wire_mode(wire_mode),
	_active_servo_count(active_servo_count)
{
	strncpy(_port, port, sizeof(_port) - 1);

	// ---- 축 ↔ 물리 서보 ID 테이블 구성 ----
	//  p=1         : 기존과 동일. 축 i = 서보 (first + i), 쓰기=읽기=같은 ID
	//  p=2, s<253  : [방식 1] 쓰기 = Secondary ID (s + i)  → 응답 없음
	//                         읽기 = 대표 (first + 2i)      → 응답 있음
	//  p=2, s>=253 : [방식 2] 쓰기 = 읽기 = 대표 (first + 2i) → 대표가 응답함
	//                         (짝의 Secondary ID를 대표와 같은 값으로 미리 설정해 둘 것)
	_servos_per_axis = (servos_per_axis == 2) ? 2 : 1;
	_secondary_start_id = secondary_start_id;
	_physical_servo_count = static_cast<uint8_t>(_active_servo_count * _servos_per_axis);

	const bool use_secondary = (_servos_per_axis == 2)
				   && (_secondary_start_id < SECONDARY_ID_DISABLED);

	for (unsigned i = 0; i < MAX_SERVOS; ++i) {
		const uint8_t primary = static_cast<uint8_t>(first_servo_id + i * _servos_per_axis);
		_servo_ids[i] = primary;                                       // 읽기 = 쌍의 대표
		_write_ids[i] = use_secondary
				? static_cast<uint8_t>(_secondary_start_id + i)  // 방식 1
				: primary;                                       // 방식 2 / 단일
	}

	for (unsigned k = 0; k < MAX_PHYSICAL_SERVOS; ++k) {
		_physical_ids[k] = static_cast<uint8_t>(first_servo_id + k);
	}"""),

("C-2 enableTorque",
"""bool Dynamixel::enableTorque(uint8_t id, bool enable)
{
	return writeRegister(id, ADDR_TORQUE_ENABLE, enable ? 1 : 0, 1);
}""",
"""bool Dynamixel::enableTorque(uint8_t id, bool enable, bool expect_status)
{
	return writeRegister(id, ADDR_TORQUE_ENABLE, enable ? 1 : 0, 1, expect_status);
}"""),

("C-3 writeRegister",
"""bool Dynamixel::writeRegister(uint8_t id, uint16_t addr, uint32_t value, uint8_t len)
{
	if (!_mutex_initialized) {
		return false;
	}

	BusLock lock(_bus_mutex);

	if (!lock.locked()) {
		return false;
	}

	return writeRegisterUnlocked(id, addr, value, len);
}""",
"""bool Dynamixel::writeRegister(uint8_t id, uint16_t addr, uint32_t value, uint8_t len, bool expect_status)
{
	if (!_mutex_initialized) {
		return false;
	}

	BusLock lock(_bus_mutex);

	if (!lock.locked()) {
		return false;
	}

	return writeRegisterUnlocked(id, addr, value, len, expect_status);
}"""),

("C-4a writeRegisterUnlocked 시그니처",
"""bool Dynamixel::writeRegisterUnlocked(uint8_t id, uint16_t addr, uint32_t value, uint8_t len)
{""",
"""bool Dynamixel::writeRegisterUnlocked(uint8_t id, uint16_t addr, uint32_t value, uint8_t len, bool expect_status)
{"""),

("C-4b ★ status 대기 생략 (핵심)",
"""	return id == DXL_BROADCAST_ID
	       || rxStatusPacket(id, nullptr, 0, TRANSACTION_TIMEOUT_MS);
}""",
"""	// broadcast(0xFE)와 Secondary ID 쓰기는 status packet이 오지 않는다.
	//   - broadcast : 전부 대답하면 버스가 깨지므로 프로토콜이 금지
	//   - Secondary : e-manual 명시 — "Status Packet will not be returned"
	// 여기서 기다리면 쓰기 한 번마다 TRANSACTION_TIMEOUT_MS(20ms)를 통째로 버리고
	// 결과까지 FAIL로 나온다.
	if (id == DXL_BROADCAST_ID || !expect_status) {
		return true;
	}

	return rxStatusPacket(id, nullptr, 0, TRANSACTION_TIMEOUT_MS);
}"""),

("C-5 isSecondaryWriteId + setConnected",
"""void Dynamixel::setConnected(uint8_t id, bool connected)
{
	for (unsigned i = 0; i < _active_servo_count; ++i) {
		if (_servo_ids[i] == id) {
			if (connected) {
				_connected_mask |= 1u << i;

			} else {
				_connected_mask &= ~(1u << i);
			}

			break;
		}
	}
}""",
"""// 이 ID로 보낸 명령에 응답이 오지 않는지 판정.
// 방식 1(Secondary ID 별도)에서만 true. 방식 2는 대표가 응답하므로 false.
bool Dynamixel::isSecondaryWriteId(uint8_t id) const
{
	if (_servos_per_axis < 2 || _secondary_start_id >= SECONDARY_ID_DISABLED) {
		return false;
	}

	for (unsigned i = 0; i < _active_servo_count; ++i) {
		if (_write_ids[i] == id) {
			return true;
		}
	}

	return false;
}

// ping 결과를 비트마스크에 기록. 쌍 모드에서는 물리 서보 8개를 각각 추적한다.
// (_connected_mask가 uint8_t라 정확히 8비트 = 물리 서보 최대 개수와 맞는다)
void Dynamixel::setConnected(uint8_t id, bool connected)
{
	for (unsigned k = 0; k < _physical_servo_count && k < MAX_PHYSICAL_SERVOS; ++k) {
		if (_physical_ids[k] == id) {
			if (connected) {
				_connected_mask |= 1u << k;

			} else {
				_connected_mask &= ~(1u << k);
			}

			break;
		}
	}
}"""),

("C-6 servicePendingCommand",
"""	case CmdType::Write:
		job.success = writeRegister(job.id, job.addr, job.value, job.len);
		break;

	case CmdType::Torque:
		job.success = enableTorque(job.id, job.value != 0);
		break;""",
"""	case CmdType::Write:
		job.success = writeRegister(job.id, job.addr, job.value, job.len, job.expect_status);
		break;

	case CmdType::Torque:
		job.success = enableTorque(job.id, job.value != 0, job.expect_status);
		break;"""),

("C-7 run() 쓰기 ID",
"""				if (angleToPosition(i, angle, position)) {
					writeRegister(_servo_ids[i], ADDR_GOAL_POSITION, position, 4);
				}""",
"""				if (angleToPosition(i, angle, position)) {
					// 쓰기는 _write_ids[]. 방식 1이면 Secondary ID(응답 없음),
					// 방식 2 / 단일이면 대표 기본 ID(응답 있음).
					writeRegister(_write_ids[i], ADDR_GOAL_POSITION, position, 4,
						      !isSecondaryWriteId(_write_ids[i]));
				}"""),

("C-8a instantiate 지역변수",
"""	int first_servo_id = 1;
	int active_servo_count = 1;
	int feedback_rate_hz = 20;""",
"""	int first_servo_id = 1;
	int active_servo_count = 1;
	int feedback_rate_hz = 20;
	int servos_per_axis = 1;        // 1 = 기존 동작(기본값)
	int secondary_start_id = 101;   // >=253 이면 Secondary 미사용(방식 2)""",
"	int servos_per_axis = 1;"),

("C-8b getopt 문자열",
"""	while ((ch = px4_getopt(argc, argv, "d:b:m:w:i:n:f:", &myoptind, &myoptarg)) != EOF) {""",
"""	while ((ch = px4_getopt(argc, argv, "d:b:m:w:i:n:f:p:s:", &myoptind, &myoptarg)) != EOF) {"""),

("C-8c -p / -s case 추가",
"""				feedback_rate_hz = static_cast<int>(parsed);
				break;
			}

		default:
			print_usage("unrecognized flag");
			return nullptr;
		}
	}""",
"""				feedback_rate_hz = static_cast<int>(parsed);
				break;
			}

		case 'p': {
				uint32_t parsed = 0;

				if (!parseUnsignedArgument(myoptarg, 1, MAX_SERVOS_PER_AXIS, parsed)) {
					print_usage("servos per axis must be 1 or 2");
					return nullptr;
				}

				servos_per_axis = static_cast<int>(parsed);
				break;
			}

		case 's': {
				uint32_t parsed = 0;

				// 다이나믹셀 규약 그대로: 0~252 활성, 253~255 비활성
				if (!parseUnsignedArgument(myoptarg, 0, 255, parsed)) {
					print_usage("secondary start ID must be in [0, 255] (>=253 = unused)");
					return nullptr;
				}

				secondary_start_id = static_cast<int>(parsed);
				break;
			}

		default:
			print_usage("unrecognized flag");
			return nullptr;
		}
	}"""),

("C-8d 검증 + 생성자 호출",
"""	if (first_servo_id + active_servo_count - 1 > 252) {
		print_usage("active servo ID range must end at or below 252");
		return nullptr;
	}

	Dynamixel *instance = new Dynamixel(device_name, baudrate, run_mode, wire_mode,
					    static_cast<uint8_t>(first_servo_id),
					    static_cast<uint8_t>(active_servo_count),
					    static_cast<unsigned>(feedback_rate_hz));""",
"""	// 물리 서보 개수 = 축 개수 × 축당 서보 수
	const int physical_count = active_servo_count * servos_per_axis;

	if (first_servo_id + physical_count - 1 > 252) {
		print_usage("physical servo ID range must end at or below 252");
		return nullptr;
	}

	// 방식 1(Secondary ID 별도)일 때만 범위/겹침 검사
	if (servos_per_axis > 1 && secondary_start_id < static_cast<int>(SECONDARY_ID_DISABLED)) {
		if (secondary_start_id + active_servo_count - 1 > 252) {
			print_usage("secondary ID range must end at or below 252");
			return nullptr;
		}

		// Secondary ID 구간이 기본 ID 구간과 겹치면
		// 어느 서보가 응답하는지 알 수 없게 된다.
		const bool overlap = (secondary_start_id <= first_servo_id + physical_count - 1)
				     && (first_servo_id <= secondary_start_id + active_servo_count - 1);

		if (overlap) {
			print_usage("secondary ID range must not overlap the primary ID range "
				    "(use -s 255 for the shared-primary scheme)");
			return nullptr;
		}
	}

	Dynamixel *instance = new Dynamixel(device_name, baudrate, run_mode, wire_mode,
					    static_cast<uint8_t>(first_servo_id),
					    static_cast<uint8_t>(active_servo_count),
					    static_cast<unsigned>(feedback_rate_hz),
					    static_cast<uint8_t>(servos_per_axis),
					    static_cast<uint8_t>(secondary_start_id));"""),

("C-9 print_status 매핑 출력",
"""	for (unsigned i = 0; i < _active_servo_count; ++i) {
		PX4_INFO("servo %u id=%u connected=%s zero=%" PRId32 " dir=%" PRId32
			 " min=%" PRId32 " max=%" PRId32,
			 i + 1, static_cast<unsigned>(_servo_ids[i]),
			 (_connected_mask & (1u << i)) ? "yes" : "no",
			 _zero_raw[i], _direction[i], _min_raw[i], _max_raw[i]);
	}""",
"""	const char *pair_scheme = (_servos_per_axis < 2) ? "single"
				  : (_secondary_start_id < SECONDARY_ID_DISABLED)
				  ? "pair/secondary" : "pair/shared-primary";

	PX4_INFO("pairing: %s, %u servo(s)/axis, secondary base=%u, physical servos=%u",
		 pair_scheme,
		 static_cast<unsigned>(_servos_per_axis),
		 static_cast<unsigned>(_secondary_start_id),
		 static_cast<unsigned>(_physical_servo_count));

	for (unsigned i = 0; i < _active_servo_count; ++i) {
		PX4_INFO("axis %u write_id=%u read_id=%u zero=%" PRId32 " dir=%" PRId32
			 " min=%" PRId32 " max=%" PRId32,
			 i + 1, static_cast<unsigned>(_write_ids[i]),
			 static_cast<unsigned>(_servo_ids[i]),
			 _zero_raw[i], _direction[i], _min_raw[i], _max_raw[i]);
	}

	for (unsigned k = 0; k < _physical_servo_count && k < MAX_PHYSICAL_SERVOS; ++k) {
		PX4_INFO("  physical id=%u connected=%s",
			 static_cast<unsigned>(_physical_ids[k]),
			 (_connected_mask & (1u << k)) ? "yes" : "no");
	}"""),

# write 블록은 read 블록과 꼬리가 완전히 같다. cmd.value 줄까지 포함해야 유일해진다.
("C-10a write 명령 expect_status",
"""  \t\tcmd.value = value;
  \t\tcmd.len = length;
  \t\tconst bool ok = submitCommand(cmd);""",
"""  \t\tcmd.value = value;
  \t\tcmd.len = length;
		// Secondary ID로 쓰면 응답이 안 오므로 자동으로 기다리지 않게 한다
		cmd.expect_status = !instance->isSecondaryWriteId(id);

		// EEPROM 영역은 Secondary ID로 쓸 수 없다 (서보가 조용히 무시한다).
		// 응답도 없어서 성공처럼 보이므로 여기서 미리 막는다.
		if (!cmd.expect_status && address < 64) {
			PX4_WARN("addr=%u는 EEPROM이라 Secondary ID로 쓸 수 없다 - 개별 기본 ID를 쓸 것",
				 static_cast<unsigned>(address));
			return 1;
		}

  \t\tconst bool ok = submitCommand(cmd);"""),

("C-10b torque 명령 expect_status",
"""		cmd.type = CmdType::Torque;
		cmd.id = id;
  \t\tcmd.value = enable_value;
  \t\tconst bool ok = submitCommand(cmd);""",
"""		cmd.type = CmdType::Torque;
		cmd.id = id;
  \t\tcmd.value = enable_value;
		cmd.expect_status = !instance->isSecondaryWriteId(id);
  \t\tconst bool ok = submitCommand(cmd);"""),

("C-10c paircheck 명령 추가",
"""	if (strcmp(argv[0], "map") == 0) {""",
"""	// [추가] 쌍 전류 점검: 같은 축의 두 서보가 서로 밀고 있지 않은지 확인.
	//   정상이면 두 값의 부호가 같거나 둘 다 0 근처다.
	//   부호가 반대로 크게 나오면 영점(Homing Offset)이 어긋나 서로 싸우는 중이다.
	if (strcmp(argv[0], "paircheck") == 0) {
		if (argc != 2) {
			return print_usage("paircheck requires: <axis 1..4>");
		}

		if (instance->_servos_per_axis < 2) {
			PX4_ERR("paircheck는 쌍 모드(-p 2)에서만 의미가 있다");
			return 1;
		}

		uint32_t axis = 0;

		if (!parseUnsignedArgument(argv[1], 1, instance->_active_servo_count, axis)) {
			return print_usage("paircheck axis is out of range");
		}

		const unsigned index = static_cast<unsigned>(axis - 1u);
		const uint8_t id_a = instance->_servo_ids[index];       // 쌍의 대표
		const uint8_t id_b = static_cast<uint8_t>(id_a + 1);    // 그 짝
		int32_t current[2] {0, 0};

		for (unsigned k = 0; k < 2; ++k) {
			PendingCommand cmd {};
			cmd.type = CmdType::Read;
			cmd.id = (k == 0) ? id_a : id_b;
			cmd.addr = ADDR_PRESENT_CURRENT;
			cmd.len = 2;

			if (!submitCommand(cmd)) {
				PX4_ERR("paircheck: id=%u 전류 읽기 실패", static_cast<unsigned>(cmd.id));
				return 1;
			}

			// Present Current는 부호 있는 16비트 → 음수로 복원
			current[k] = static_cast<int16_t>(static_cast<uint16_t>(cmd.result));
		}

		PX4_INFO("axis %u: id=%u current=%" PRId32 " mA  /  id=%u current=%" PRId32 " mA",
			 static_cast<unsigned>(axis),
			 static_cast<unsigned>(id_a), current[0],
			 static_cast<unsigned>(id_b), current[1]);

		if ((current[0] > 0 && current[1] < 0) || (current[0] < 0 && current[1] > 0)) {
			PX4_WARN("부호 반대 - 두 서보가 서로 밀고 있다. Homing Offset(주소 20) 재조정 필요");
		}

		return 0;
	}

	if (strcmp(argv[0], "map") == 0) {""",
'	if (strcmp(argv[0], "paircheck") == 0) {'),

("C-11a print_usage 옵션",
"""	PRINT_MODULE_USAGE_PARAM_INT('n', 1, 1, 4, "Number of consecutive servo IDs", true);
	PRINT_MODULE_USAGE_PARAM_INT('f', 20, 1, 100, "Feedback rate in auto mode", true);""",
"""	PRINT_MODULE_USAGE_PARAM_INT('n', 1, 1, 4, "Number of axes", true);
	PRINT_MODULE_USAGE_PARAM_INT('f', 20, 1, 100, "Feedback rate in auto mode", true);
	PRINT_MODULE_USAGE_PARAM_INT('p', 1, 1, 2, "Physical servos per axis (2 = paired)", true);
	PRINT_MODULE_USAGE_PARAM_INT('s', 101, 0, 255, "Secondary ID of axis 1 (>=253 = shared-primary)", true);"""),

("C-11b print_usage paircheck",
"""	PRINT_MODULE_USAGE_COMMAND_DESCR("map", "map <channel 1..4> <angle_rad>");""",
"""	PRINT_MODULE_USAGE_COMMAND_DESCR("map", "map <channel 1..4> <angle_rad>");
	PRINT_MODULE_USAGE_COMMAND_DESCR("paircheck", "paircheck <axis 1..4> (쌍 전류 비교)");""",
'	PRINT_MODULE_USAGE_COMMAND_DESCR("paircheck",'),

("C-11c print_usage 예제",
"""$ dynamixel start -d /dev/ttyS1 -b 57600 -m bench -w single -i 1 -n 1
$ dynamixel ping 1""",
"""$ dynamixel start -d /dev/ttyS1 -b 57600 -m bench -w single -i 1 -n 1
$ dynamixel start -d /dev/ttyS1 -b 57600 -m bench -w single -i 1  -n 1 -p 2 -s 101
$ dynamixel start -d /dev/ttyS1 -b 57600 -m bench -w single -i 11 -n 1 -p 2 -s 255
$ dynamixel paircheck 1
$ dynamixel ping 1"""),
]

GREEN, RED, YELL, GRAY, RESET = "\033[32m", "\033[31m", "\033[33m", "\033[90m", "\033[0m"


def apply_file(path, edits, dry_run):
    """한 파일에 edits를 전부 적용. (성공여부, 새내용, 로그) 반환"""
    if not os.path.isfile(path):
        return False, None, [f"{RED}[!] 파일이 없다: {path}{RESET}",
                             f"    레포 루트에서 실행했는지 확인할 것"]

    with open(path, encoding="utf-8") as f:
        text = f.read()

    log = [f"\n{path}"]
    ok_all = True
    n_done = n_skip = 0

    for item in edits:
        name, old, new = item[0], item[1], item[2]
        guard = item[3] if len(item) > 3 else None

        # guard: '이미 적용됨'을 가리키는 표식.
        # old 가 new 안에 그대로 들어 있는 항목은 guard 없이는
        # 두 번 실행했을 때 중복 적용되므로 반드시 필요하다.
        if guard is not None and guard in text:
            log.append(f"  {GRAY}SKIP{RESET} {name}  (이미 적용됨)")
            n_skip += 1
            continue

        cnt = text.count(old)

        if cnt == 1:
            text = text.replace(old, new, 1)
            log.append(f"  {GREEN}OK  {RESET} {name}")
            n_done += 1

        elif cnt == 0 and text.count(new) >= 1:
            log.append(f"  {GRAY}SKIP{RESET} {name}  (이미 적용됨)")
            n_skip += 1

        elif cnt == 0:
            log.append(f"  {RED}MISS{RESET} {name}  (원본 문자열을 못 찾음)")
            ok_all = False

        else:
            log.append(f"  {RED}DUP {RESET} {name}  ({cnt}곳에서 발견 - 앵커가 모호함)")
            ok_all = False

    log.append(f"  → 적용 {n_done} / 건너뜀 {n_skip} / 전체 {len(edits)}")
    return ok_all, text, log


def selfcheck():
    """스크립트 자체 무결성: old 가 new 의 부분문자열인데 guard 가 없으면
    두 번 실행 시 중복 적용된다. 그런 항목이 남아 있으면 즉시 중단한다."""
    broken = [it[0] for it in (HPP_EDITS + CPP_EDITS)
              if it[1] in it[2] and len(it) < 4]

    if broken:
        print(f"{RED}[스크립트 결함] guard 가 빠진 항목:{RESET}")
        for b in broken:
            print(f"   - {b}")
        return False

    return True


def main():
    dry_run = "--dry-run" in sys.argv
    revert = "--revert" in sys.argv

    if not selfcheck():
        return 2

    if revert:
        for p in (HPP, CPP):
            bak = p + ".bak"
            if os.path.isfile(bak):
                shutil.copy2(bak, p)
                print(f"{GREEN}복구{RESET} {p}  <-  {bak}")
            else:
                print(f"{YELL}백업 없음{RESET} {bak}")
        return 0

    results = []
    all_ok = True

    for path, edits in ((HPP, HPP_EDITS), (CPP, CPP_EDITS)):
        ok, text, log = apply_file(path, edits, dry_run)
        print("\n".join(log))
        results.append((path, text))
        all_ok = all_ok and ok

    print()

    if not all_ok:
        print(f"{RED}실패 항목이 있어 아무것도 쓰지 않았다.{RESET}")
        print("  원인 후보:")
        print("   - 레포가 feature/servo-allocation 브랜치가 아니다")
        print("   - 이 파일을 손으로 이미 고쳤다")
        print("   - git pull 을 안 했다")
        print("  확인:  git status && git branch --show-current")
        return 1

    if dry_run:
        print(f"{YELL}--dry-run: 검사만 했고 파일은 그대로다.{RESET}")
        print("  실제 적용:  python3 apply_pair_patch.py")
        return 0

    for path, text in results:
        bak = path + ".bak"
        if not os.path.isfile(bak):
            shutil.copy2(path, bak)
            print(f"{GRAY}백업{RESET} {bak}")

        with open(path, "w", encoding="utf-8") as f:
            f.write(text)
        print(f"{GREEN}적용{RESET} {path}")

    print(f"\n{GREEN}전부 적용 완료.{RESET}  다음:")
    print("  make px4_fmu-v6c_default")
    print("\n되돌리려면:  python3 apply_pair_patch.py --revert")
    return 0


if __name__ == "__main__":
    sys.exit(main())
