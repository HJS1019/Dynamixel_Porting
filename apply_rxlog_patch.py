#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
다이나믹셀 raw 바이트 진단 패치

목적
  지금 status 의 timeout / crc 숫자만으로는
    (a) 회선이 아예 조용한 것            = 서보 무응답 / 신호가 안 나감
    (b) 바이트는 오는데 패킷이 안 맞는 것 = 보드레이트 불일치 / 파형 왜곡
  를 구분할 수 없다. 이 패치는 마지막 트랜잭션의
  송신·수신 raw 바이트를 그대로 기록해서 status 에 찍어준다.

하는 일
  dynamixel.hpp  1곳
  dynamixel.cpp  4곳

안전장치
  - 치환 문자열이 정확히 1번 나오지 않으면 실패로 기록
  - 하나라도 실패하면 아무것도 쓰지 않음 (전부 적용 or 전무)
  - .bak2 백업 생성
  - 두 번 실행해도 중복 적용되지 않음

사용법
  cd ~/Desktop/Dynamixel_Porting
  python3 apply_rxlog_patch.py --dry-run   # 검사만
  python3 apply_rxlog_patch.py             # 적용
  python3 apply_rxlog_patch.py --revert    # 원복
"""

import os
import shutil
import sys

HPP = "src/drivers/dynamixel/dynamixel.hpp"
CPP = "src/drivers/dynamixel/dynamixel.cpp"
BAK = ".bak2"

# ============================================================
#  dynamixel.hpp  (1곳)
# ============================================================
HPP_EDITS = [

("H-1 진단용 캡처 버퍼 멤버",
"""	uint32_t _tx_packet_count{0};
	uint32_t _rx_status_count{0};
	uint32_t _timeout_count{0};
	uint32_t _rx_crc_error_count{0};
	uint32_t _rx_device_error_count{0};
	uint8_t _connected_mask{0};""",
"""	uint32_t _tx_packet_count{0};
	uint32_t _rx_status_count{0};
	uint32_t _timeout_count{0};
	uint32_t _rx_crc_error_count{0};
	uint32_t _rx_device_error_count{0};
	uint8_t _connected_mask{0};

	// ---- [진단] 마지막 트랜잭션의 raw 바이트 ----
	//  TX 캡처와 RX 캡처를 나란히 보면 다음을 구분할 수 있다.
	//   RX 0바이트          : 회선 침묵 (서보가 응답 안 함 / 신호가 안 나감)
	//   RX == TX            : single-wire 에코만 돌아옴 (역시 서보 무응답)
	//   RX 가 엉뚱한 바이트 : 보드레이트 불일치 또는 파형 왜곡
	//   RX 에 FF FF FD 포함 : 서보가 제대로 응답 중
	static constexpr unsigned RX_CAPTURE_MAX = 32;
	static constexpr unsigned TX_CAPTURE_MAX = 16;
	uint32_t _rx_byte_count{0};
	uint8_t  _rx_capture[RX_CAPTURE_MAX] {};
	uint8_t  _tx_capture[TX_CAPTURE_MAX] {};
	uint8_t  _rx_capture_len{0};
	uint8_t  _tx_capture_len{0};""",
"_rx_byte_count{0}"),
]

# ============================================================
#  dynamixel.cpp  (4곳)
# ============================================================
CPP_EDITS = [

("C-1 serialRead 에서 수신 바이트 기록",
"""		px4_usleep(100);
	}

	return total;
}

bool Dynamixel::flushInput()""",
"""		px4_usleep(100);
	}

	// [진단] 회선에서 실제로 들어온 raw 바이트를 그대로 적어둔다.
	//   여기는 모든 수신 경로(헤더 동기화/본문/CRC)가 거쳐가는 단일 지점이라
	//   이 한 곳만 잡으면 트랜잭션 전체의 수신 바이트가 모인다.
	if (total > 0) {
		_rx_byte_count += static_cast<uint32_t>(total);

		for (int i = 0; i < total && _rx_capture_len < RX_CAPTURE_MAX; ++i) {
			_rx_capture[_rx_capture_len++] = buf[i];
		}
	}

	return total;
}

bool Dynamixel::flushInput()""",
"_rx_byte_count +="),

("C-2 flushInput 에서 수신 캡처 초기화",
"""	const int r = tcflush(_uart_fd, TCIFLUSH);

	if (r != 0) {
		PX4_DEBUG("flushInput: tcflush 실패 r=%d errno=%d - 무시하고 진행", r, errno);
	}

	return true;   // ★ tcflush 실패해도 통신은 계속 진행
}""",
"""	const int r = tcflush(_uart_fd, TCIFLUSH);

	if (r != 0) {
		PX4_DEBUG("flushInput: tcflush 실패 r=%d errno=%d - 무시하고 진행", r, errno);
	}

	// [진단] flushInput 은 모든 송신 직전에 불린다 =  새 트랜잭션의 시작점.
	//        여기서 수신 캡처를 비워야 status 가 '마지막 1회'를 보여준다.
	_rx_capture_len = 0;

	return true;   // ★ tcflush 실패해도 통신은 계속 진행
}""",
"_rx_capture_len = 0;"),

("C-3 txPacket 에서 송신 바이트 기록",
"""	++_tx_packet_count;
	return written;
}""",
"""	// [진단] 보낸 바이트를 적어둔다. 수신 캡처와 비교하면
	//        돌아온 게 '우리 에코'인지 '서보 응답'인지 바로 보인다.
	_tx_capture_len = 0;

	for (uint32_t i = 0; i < total_len && _tx_capture_len < TX_CAPTURE_MAX; ++i) {
		_tx_capture[_tx_capture_len++] = packet[i];
	}

	++_tx_packet_count;
	return written;
}""",
"_tx_capture_len = 0;"),

("C-4 print_status 에 덤프 출력",
"""	PX4_INFO("packets: tx=%" PRIu32 " status=%" PRIu32 " timeout=%" PRIu32
		 " crc=%" PRIu32 " device_error=%" PRIu32,
		 _tx_packet_count, _rx_status_count, _timeout_count,
		 _rx_crc_error_count, _rx_device_error_count);""",
"""	PX4_INFO("packets: tx=%" PRIu32 " status=%" PRIu32 " timeout=%" PRIu32
		 " crc=%" PRIu32 " device_error=%" PRIu32,
		 _tx_packet_count, _rx_status_count, _timeout_count,
		 _rx_crc_error_count, _rx_device_error_count);

	// ---- [진단] 마지막 트랜잭션 raw 덤프 ----
	{
		static const char kHex[] = "0123456789ABCDEF";
		char line[RX_CAPTURE_MAX * 3 + 1] {};

		for (unsigned i = 0; i < _tx_capture_len; ++i) {
			line[i * 3]     = kHex[(_tx_capture[i] >> 4) & 0x0F];
			line[i * 3 + 1] = kHex[_tx_capture[i] & 0x0F];
			line[i * 3 + 2] = ' ';
		}

		line[_tx_capture_len * 3] = '\\0';
		PX4_INFO("last TX (%u B): %s", static_cast<unsigned>(_tx_capture_len), line);

		for (unsigned i = 0; i < _rx_capture_len; ++i) {
			line[i * 3]     = kHex[(_rx_capture[i] >> 4) & 0x0F];
			line[i * 3 + 1] = kHex[_rx_capture[i] & 0x0F];
			line[i * 3 + 2] = ' ';
		}

		line[_rx_capture_len * 3] = '\\0';

		if (_rx_capture_len == 0) {
			PX4_INFO("last RX (0 B): <침묵 - 한 바이트도 안 들어옴>");

		} else {
			PX4_INFO("last RX (%u B): %s", static_cast<unsigned>(_rx_capture_len), line);
		}

		PX4_INFO("rx bytes total=%" PRIu32, _rx_byte_count);
	}""",
"last TX (%u B)"),
]

GREEN, RED, YELL, GRAY, RESET = "\033[32m", "\033[31m", "\033[33m", "\033[90m", "\033[0m"


def selfcheck():
    broken = [it[0] for it in (HPP_EDITS + CPP_EDITS)
              if it[1] in it[2] and len(it) < 4]

    if broken:
        print(f"{RED}[스크립트 결함] guard 가 빠진 항목:{RESET}")
        for b in broken:
            print(f"   - {b}")
        return False

    return True


def apply_file(path, edits):
    if not os.path.isfile(path):
        return False, None, [f"{RED}[!] 파일이 없다: {path}{RESET}",
                             "    레포 루트에서 실행했는지 확인할 것"]

    with open(path, encoding="utf-8") as f:
        text = f.read()

    log = [f"\n{path}"]
    ok_all = True
    n_done = n_skip = 0

    for item in edits:
        name, old, new = item[0], item[1], item[2]
        guard = item[3] if len(item) > 3 else None

        if guard is not None and guard in text:
            log.append(f"  {GRAY}SKIP{RESET} {name}  (이미 적용됨)")
            n_skip += 1
            continue

        cnt = text.count(old)

        if cnt == 1:
            text = text.replace(old, new, 1)
            log.append(f"  {GREEN}OK  {RESET} {name}")
            n_done += 1

        elif cnt == 0 and new in text:
            log.append(f"  {GRAY}SKIP{RESET} {name}  (이미 적용됨)")
            n_skip += 1

        elif cnt == 0:
            log.append(f"  {RED}MISS{RESET} {name}  (원본 문자열을 못 찾음)")
            ok_all = False

        else:
            log.append(f"  {RED}DUP {RESET} {name}  ({cnt}곳 - 앵커가 모호함)")
            ok_all = False

    log.append(f"  → 적용 {n_done} / 건너뜀 {n_skip} / 전체 {len(edits)}")
    return ok_all, text, log


def main():
    dry_run = "--dry-run" in sys.argv
    revert = "--revert" in sys.argv

    if not selfcheck():
        return 2

    if revert:
        for p in (HPP, CPP):
            bak = p + BAK
            if os.path.isfile(bak):
                shutil.copy2(bak, p)
                print(f"{GREEN}복구{RESET} {p}  <-  {bak}")
            else:
                print(f"{YELL}백업 없음{RESET} {bak}")
        return 0

    results = []
    all_ok = True

    for path, edits in ((HPP, HPP_EDITS), (CPP, CPP_EDITS)):
        ok, text, log = apply_file(path, edits)
        print("\n".join(log))
        results.append((path, text))
        all_ok = all_ok and ok

    print()

    if not all_ok:
        print(f"{RED}실패 항목이 있어 아무것도 쓰지 않았다.{RESET}")
        print("  확인:  git status && git branch --show-current")
        print("  이 패치는 feature/pair-servo (쌍 패치 적용본) 기준이다.")
        return 1

    if dry_run:
        print(f"{YELL}--dry-run: 검사만 했고 파일은 그대로다.{RESET}")
        return 0

    for path, text in results:
        bak = path + BAK
        if not os.path.isfile(bak):
            shutil.copy2(path, bak)
            print(f"{GRAY}백업{RESET} {bak}")

        with open(path, "w", encoding="utf-8") as f:
            f.write(text)
        print(f"{GREEN}적용{RESET} {path}")

    print(f"\n{GREEN}완료.{RESET}  다음:")
    print("  make px4_fmu-v6c_default")
    print("\n되돌리기:  python3 apply_rxlog_patch.py --revert")
    return 0


if __name__ == "__main__":
    sys.exit(main())
