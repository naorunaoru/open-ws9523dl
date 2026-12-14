#!/usr/bin/env python3
"""End-to-end offline emulator verification for compiled ws9523dl_rx.bin.

Loads the raw Cortex-M0 binary into libm052_sim (.dylib / .so: cycle-accurate ARMv6-M +
M052LBN peripherals + virtual A7137 2 Mbps FSK radio + virtual ES7144S 24-bit I2S DAC)
and verifies:
  1. Boot, GIO2 auto-detect, 16-channel A7137 VCO/IF calibration,
     runtime ES7144S MCLK ratio switching (384x / 640x / 128x @ 30.72 MHz), and 24-bit test tone.
  2. Cold-search acquisition, 302 us 24-byte Feedback replies, N=3 countdown channel hop
     (2469.5 -> 2479.5 MHz), bit-exact 0-LSB 24-bit passthrough on both -90.3 dBFS quiet bass
     (+-265 counts) and >16-bit loud kicks (+-62,000 counts) across 0x00000077 and 0x00000088
     headers, plus clickless 4 ms fade-out when RF audio stops.
  3. Optional real PlutoSDR-captured TAB8905 RF packets (fast-handoff-3/packets.jsonl),
     when local capture fixtures are present.
  4. Optional real PlutoSDR loud kick capture (kick-dropout-1/frames.json), asserting 0-LSB
     24-bit match against two-copy reference reconstruction when local fixtures are present.
  5. Pop-immunity fault injection: 0 dBFS single-copy payload spike, all-zero false Packet B,
     CRC-aliased header counter bit-flip, and 15 ms mid-peak RF dropout recovery.
  6. Host feedback staging, activation, on-air layout, CRC, timing and restoration.
  7. Isolated Packet A recovery across all eight interleaver phases.
  8. Matching high-bit errors in both PCM copies and a sustained change control.
  9. Cumulative UART spike rejects, independent of ordinary interpolation.
 10. Matching corruptions adjacent to missing de-interleaved samples.
 11. Three-bit audio header echo, repeated tokens, CRC errors and wraparound.
 12. Scheduled off-channel replies, invalid or missing beacons and return timing.
 13. Background RSSI across 16 codes with a temporary host override.
 14. Single byte-6 pulses on 01–0F, bad beacon rejection and uninterrupted audio.
 15. Sustained starvation, off-channel countdowns and missing landing beacons.
 16. Inhibit automatic requests in mode 0x88 or under a table override.
"""

import ctypes
import json
import math
import os
from pathlib import Path
from unittest import SkipTest
import sys

FW_DIR = Path(__file__).resolve().parent
REPO_ROOT = FW_DIR.parent.parent
CAPTURES = Path(os.environ.get("WS9523DL_CAPTURES",
                               REPO_ROOT / "subwoofer/analysis/evidence/sdr-2026-11-06"))
SDR_TOOLS_DIR = REPO_ROOT / "tools" / "sdr"
if SDR_TOOLS_DIR.is_dir():
    sys.path.insert(0, str(SDR_TOOLS_DIR))
try:
    from feedback_packets import feedback_check  # type: ignore  # noqa: E402
except ImportError:
    feedback_check = None

CTRL_SYNC_ID = 0x91D37F56
AUDIO_SYNC_ID = 0x27DA7F56
ROW_PHASE = [0, 6, 2, 4, 1, 7, 3, 5]


def code_to_k(code: int) -> int:
    return ((code & 3) << 2) | ((code >> 2) & 3)


def code_to_chn(code: int) -> int:
    return 9 + 10 * code_to_k(code)


def mhz_to_code(mhz: float) -> int:
    k = int(round((mhz - 2404.5) / 5.0))
    return ((k & 3) << 2) | ((k >> 2) & 3)


def wis_crc16_air(air: bytes, n: int) -> int:
    assert n % 4 == 0 and len(air) >= n
    crc = 0xFFFFFFFF
    for i in range(n - 2):
        crc ^= air[i ^ 3]
        for _ in range(8):
            crc = (crc >> 1) ^ (0xEDB88320 if (crc & 1) else 0)
    return crc & 0xFFFF


def verify_feedback_packet(fb: bytes) -> bool:
    if len(fb) != 24 or fb[:4] != bytes(4) or fb[6] != 0 or (fb[7] & ~0x38) != 0:
        return False
    if wis_crc16_air(fb, 24) != int.from_bytes(fb[20:22], "big"):
        return False
    if feedback_check is not None and feedback_check(fb) is not True:
        return False
    return True


def build_advertisement(cc: int, rr: int, ss: int, disc: int = 0xABEF) -> bytes:
    pkt = bytearray([0x00, cc & 0x0F, (disc >> 8) & 0xFF, disc & 0xFF, 0x00, 0x00, rr & 0x0F, ss & 0xFF])
    c = wis_crc16_air(pkt, 8)
    pkt[4] = (c >> 8) & 0xFF
    pkt[5] = c & 0xFF
    return bytes(pkt)


def pack_word32(s24: int, low8: int = 0x42) -> bytes:
    u24 = s24 & 0xFFFFFF
    return bytes([low8 & 0xFF, (u24 >> 16) & 0xFF, (u24 >> 8) & 0xFF, u24 & 0xFF])


def sample_index(frame_start: int, phase: int, word: int) -> int:
    r, c = divmod(word, 8)
    q = phase + r
    return frame_start - 8 * phase + 64 * (q // 8) + 8 * c + ROW_PHASE[q % 8]


def build_audio_pair(group_S: int, counter: int, phase: int, mode: int, signal_fn) -> tuple[bytes, bytes]:
    words = []
    for w in range(40):
        idx = sample_index(group_S, phase, w)
        words.append(pack_word32(signal_fn(idx), low8=(idx * 37) & 0xFF))
    cycle160 = b"".join(words)

    hdr = bytearray(32)
    hdr[0:4] = (counter & 0xFFFFFFFF).to_bytes(4, "big")
    hdr[4:8] = (mode & 0xFFFFFFFF).to_bytes(4, "big")
    hdr[10] = phase & 7
    hdr[11] = (group_S // 40) & 7
    c = wis_crc16_air(hdr, 12)
    hdr[8] = (c >> 8) & 0xFF
    hdr[9] = c & 0xFF

    pkt_a = bytes(hdr) + cycle160 + cycle160[:16]
    rot = cycle160[16:] + cycle160[:16]  # cycle offset 4 words (16 bytes)
    pkt_b = rot + rot[:48]
    assert len(pkt_a) == 208 and len(pkt_b) == 208
    return pkt_a, pkt_b


class FirmwareSim:
    def __init__(self):
        dylib = FW_DIR / "build" / "libm052_sim.dylib"
        if not dylib.exists():
            dylib = FW_DIR / "build" / "libm052_sim.so"
        fw_bin = (FW_DIR / "build" / "ws9523dl_rx.bin").read_bytes()
        self.lib = ctypes.CDLL(str(dylib))

        self.lib.sim_init.argtypes = [ctypes.c_char_p, ctypes.c_uint32]
        self.lib.sim_schedule_rf.argtypes = [
            ctypes.c_uint64, ctypes.c_uint8, ctypes.c_uint32,
            ctypes.c_char_p, ctypes.c_uint16, ctypes.c_uint8,
        ]
        self.lib.sim_schedule_rf.restype = ctypes.c_int
        self.lib.sim_run_until_us.argtypes = [ctypes.c_uint64]
        self.lib.sim_run_until_us.restype = ctypes.c_int
        self.lib.sim_send_uart_char.argtypes = [ctypes.c_uint8]

        self.lib.sim_get_us.restype = ctypes.c_uint64
        self.lib.sim_get_tuned_chn.restype = ctypes.c_uint32
        self.lib.sim_get_led_pin.restype = ctypes.c_uint32
        self.lib.sim_get_hclk_step_ticks.restype = ctypes.c_uint32
        self.lib.sim_get_uart_log.restype = ctypes.c_char_p

        self.lib.sim_get_rf_tx_count.restype = ctypes.c_uint32
        self.lib.sim_get_rf_tx.argtypes = [
            ctypes.c_uint32,
            ctypes.POINTER(ctypes.c_uint64),
            ctypes.POINTER(ctypes.c_uint8),
            ctypes.POINTER(ctypes.c_uint32),
            ctypes.POINTER(ctypes.c_uint16),
            ctypes.c_char_p,
        ]
        self.lib.sim_get_rf_tx.restype = ctypes.c_int

        self.lib.sim_get_i2s_count.restype = ctypes.c_uint32
        self.lib.sim_get_i2s_right_count.restype = ctypes.c_uint32
        self.lib.sim_get_i2s_format_errors.restype = ctypes.c_uint32
        self.lib.sim_get_i2s_left.restype = ctypes.POINTER(ctypes.c_int32)
        self.lib.sim_get_i2s_right.restype = ctypes.POINTER(ctypes.c_int32)
        self.lib.sim_get_i2s_left_us.restype = ctypes.POINTER(ctypes.c_uint64)

        self.fw_bin = fw_bin
        self.reset()

    def reset(self):
        self.lib.sim_init(self.fw_bin, len(self.fw_bin))

    def schedule_rf(self, start_us: int, code: int, sync_id: int, payload: bytes, rssi: int = 0x9A):
        rc = self.lib.sim_schedule_rf(start_us, code_to_chn(code), sync_id, payload, len(payload), rssi)
        assert rc == 0, f"sim_schedule_rf failed: {rc}"

    def run_until(self, target_us: int):
        rc = self.lib.sim_run_until_us(target_us)
        if rc != 0:
            fault_pc = -rc - 1
            raise RuntimeError(f"CPU faulted at PC=0x{fault_pc:04x}")

    def uart_log(self) -> str:
        return self.lib.sim_get_uart_log().decode("latin1")

    def rf_tx_packets(self) -> list[dict]:
        n = self.lib.sim_get_rf_tx_count()
        out = []
        for i in range(n):
            pre_us = ctypes.c_uint64()
            chn = ctypes.c_uint8()
            sid = ctypes.c_uint32()
            plen = ctypes.c_uint16()
            buf = ctypes.create_string_buffer(64)
            assert self.lib.sim_get_rf_tx(i, ctypes.byref(pre_us), ctypes.byref(chn),
                                          ctypes.byref(sid), ctypes.byref(plen), buf) == 0
            out.append({
                "preamble_us": pre_us.value,
                "chn": chn.value,
                "sync_id": sid.value,
                "payload": buf.raw[: plen.value],
            })
        return out

    def i2s_samples(self) -> tuple[list[int], list[int]]:
        nl = self.lib.sim_get_i2s_count()
        nr = self.lib.sim_get_i2s_right_count()
        pl = self.lib.sim_get_i2s_left()
        pr = self.lib.sim_get_i2s_right()
        return [pl[i] for i in range(nl)], [pr[i] for i in range(nr)]


def test_boot_clocks_and_test_tone():
    sim = FirmwareSim()
    sim.run_until(15_000)  # 15 ms boot + 16-channel A7137 calibration
    log = sim.uart_log()
    assert "WS9523DL open 24-bit RX fw booted" in log, log
    assert "A7137 spi=1 cal=1 GIO2=P0.2 r32=0x55 IF=0x06 VCOC=0x04 fail=0x0000" in log, log
    assert sim.lib.sim_get_i2s_format_errors() == 0

    # Exercise live clock switching ('c' cycles 30.72M/3.072M -> 30.72M/5.12M -> 30.72M/1.024M -> 30.72M/3.072M)
    assert sim.lib.sim_get_hclk_step_ticks() == 125  # 30.72 MHz (3.072 MHz 384x MCLK!)
    assert "HCLK=30720000 MCLK=3072000" in log, log
    sim.lib.sim_send_uart_char(ord("c"))
    sim.run_until(18_000)
    assert "MCLK=5120000" in sim.uart_log()
    sim.lib.sim_send_uart_char(ord("c"))
    sim.run_until(21_000)
    assert "MCLK=1024000" in sim.uart_log()
    sim.lib.sim_send_uart_char(ord("c"))
    sim.run_until(24_000)
    assert "MCLK=3072000" in sim.uart_log()

    # Exercise built-in 24-bit 62.5 Hz sine test generator ('t')
    sim.lib.sim_send_uart_char(ord("t"))
    sim.run_until(45_000)  # 21 ms => >1 full 62.5 Hz cycle (16 ms)
    left, right = sim.i2s_samples()
    assert max(left[-150:]) == 2097152 and min(left[-150:]) == -2097152
    # Left and Right channels carry identical mono subwoofer words on every frame
    tail_r = right[-140:-1]
    assert tail_r == left[-140:-1] or tail_r == left[-141:-2]
    assert sim.lib.sim_get_i2s_format_errors() == 0
    print("[PASS] Scenario 1: Boot, GIO2 auto-detect, 16-ch A7137 cal, clock profiles, 24-bit test tone")


def test_quiet_24bit_bass_hop_and_mute():
    sim = FirmwareSim()

    # Exact deterministic 24-bit waveform:
    # - Samples < 360: -90.3 dBFS 75 Hz sine (+-265 counts in 24-bit; +-1 LSB in 16-bit!)
    # - Samples >= 360: +-62,000 counts (> 16-bit signed range!) + +-265 quiet ripple
    def signal_fn(idx: int) -> int:
        quiet = int(round(265.0 * math.sin(2.0 * math.pi * 75.0 * idx / 8000.0)))
        if idx < 360:
            return quiet
        loud = int(round(62000.0 * math.sin(2.0 * math.pi * 55.0 * idx / 8000.0)))
        return loud + quiet

    # Initial search dwells on code 0x07 (2469.5 MHz).
    # At t = 20,000 us, soundbar sends Advertisement on 0x07 advertising 0x07 -> triggers startup reply
    # and first Audio Header arrives at t = 20,702 us (slot 0).
    t_adv0 = 20_000
    sim.schedule_rf(t_adv0, 0x07, CTRL_SYNC_ID, build_advertisement(0x07, 0x07, 0x05), rssi=0xA4)

    t_slot0 = t_adv0 + 702
    c0 = 0x1000_0000  # 16 MHz counter; phase0 = (c0 // 16000) % 8
    rel = (c0 // 16000) % 8

    # Slots 0..27 (140 ms total):
    # - At slot 7 + 4,298 us (t_slot0 + 39,298 us): 40 ms after RR=07 the beacon is on RR=0F. It announces a hop to 0x0F (2479.5 MHz)
    #   with countdown N = 3 (SS = 0x35)!
    #   Per wireless-protocol.md:
    #     Last old-channel (0x07) header  = T_adv + 5*3 - 4.298 ms = slot 10
    #     Retune in quiet guard interval  = T_adv + 5*3 - 1.500 ms = slot 10 + 2.798 ms
    #     First new-channel (0x0F) header = T_adv + 5*3 + 0.702 ms = slot 11!
    # - Slots 22..27: mode switches from 0x00000077 to 0x00000088 while audio continues
    #   (must pass through unmuted at bit-exact unity!), followed by RF audio stop after slot 27
    #   while beacon at slot 39 keeps link alive -> verifies clickless 8 ms fade-out to 0.
    t_adv_hop = t_slot0 + 7 * 5000 + 4298
    for n in range(28):
        t_a = t_slot0 + n * 5000
        group_S = n * 40
        counter = (c0 + n * 80000) & 0xFFFFFFFF
        phase = ((counter // 16000) - rel) % 8
        mode = 0x00000077 if n < 22 else 0x00000088
        ch_code = 0x07 if n < 11 else 0x0F

        pkt_a, pkt_b = build_audio_pair(group_S, counter, phase, mode, signal_fn)
        sim.schedule_rf(t_a, ch_code, AUDIO_SYNC_ID, pkt_a, rssi=0xA6)
        sim.schedule_rf(t_a + 1005, ch_code, AUDIO_SYNC_ID, pkt_b, rssi=0xA6)

        if n == 7:
            sim.schedule_rf(t_adv_hop, 0x0F, CTRL_SYNC_ID, build_advertisement(0x0F, 0x0F, 0x35), rssi=0xA8)
        if n == 23:
            # Next 80 ms beacon on new carrier 0x0F
            sim.schedule_rf(t_a + 4298, 0x0F, CTRL_SYNC_ID, build_advertisement(0x0F, 0x0F, 0x05), rssi=0xAC)

    # Third 80 ms beacon after slot 27 audio stop
    t_adv_tail = t_slot0 + 39 * 5000 + 4298
    sim.schedule_rf(t_adv_tail, 0x0F, CTRL_SYNC_ID, build_advertisement(0x0F, 0x0F, 0x05), rssi=0xAC)

    sim.run_until(t_slot0 + 44 * 5000)
    assert sim.lib.sim_get_i2s_format_errors() == 0
    assert sim.lib.sim_get_led_pin() == 1, "P1.2 status output should be high while linked"
    assert sim.lib.sim_get_tuned_chn() == code_to_chn(0x0F), "Radio did not hop to 2479.5 MHz (0x0F)"

    # 1. Check all 4 transmitted 24-byte Feedback packets
    txs = sim.rf_tx_packets()
    assert len(txs) == 4, f"Expected 4 feedback replies, got {len(txs)}"
    expected_adv_times = [t_adv0, t_adv_hop, t_slot0 + 23 * 5000 + 4298, t_adv_tail]
    for idx, (tx, t_adv) in enumerate(zip(txs, expected_adv_times)):
        assert tx["chn"] == code_to_chn(7 if idx == 0 else 15)
        delay_us = tx["preamble_us"] - t_adv
        assert 295 <= delay_us <= 310, f"Reply {idx} delay {delay_us} us outside 295..310 us!"
        assert tx["sync_id"] == CTRL_SYNC_ID and len(tx["payload"]) == 24
        fb = tx["payload"]
        assert verify_feedback_packet(fb), f"Invalid feedback reply {idx}: {fb.hex()}"
    assert txs[0]["payload"] == bytes.fromhex("00000000000000000000000000000000000000004e1f0000")
    # Last accepted groups 7, 23 and 27 carry tokens 7, 7 and 3.
    assert [tx["payload"][7] for tx in txs] == [0, 0x38, 0x38, 0x18]

    # 2. Verify BIT-EXACT 0-LSB 24-bit passthrough across -90.3 dBFS quiet bass,
    #    the N=3 channel hop (S=440), +-62,000 loud kicks, AND 0x00000088 packets (idx 776..1020)!
    left, right = sim.i2s_samples()
    ref_check = [signal_fn(i) for i in range(100, 1020)]
    anchor_seq = ref_check[:16]
    match_pos = None
    for pos in range(len(left) - len(ref_check)):
        if left[pos : pos + 16] == anchor_seq:
            match_pos = pos
            break
    assert match_pos is not None, "Could not locate bit-exact 24-bit quiet-bass waveform in I2S output!"

    actual_slice = left[match_pos : match_pos + len(ref_check)]
    diffs = [abs(a - b) for a, b in zip(actual_slice, ref_check)]
    max_err = max(diffs)
    assert max_err == 0, f"Non-zero 24-bit error ({max_err} LSB) across quiet bass / hop / 0x88 window!"
    assert left[match_pos : match_pos + len(ref_check)] == right[match_pos : match_pos + len(ref_check)]

    # 3. Verify clickless fade-out to exact 0 after RF audio stops following slot 27
    assert all(v == 0 for v in left[-100:]), f"Tail did not fade cleanly to 0 after audio stop: {left[-20:]}"
    print(
        f"[PASS] Scenario 2: 4/4 Feedback CRCs valid (delay={txs[0]['preamble_us'] - t_adv0} us), "
        f"lossless N=3 hop 2469.5->2479.5 MHz, {len(ref_check)}/{len(ref_check)} samples bit-exact "
        f"(0 LSB error across +-265 quiet bass, +-62000 loud kicks & 0x00000088 headers), clean stream-stop fade"
    )


def test_real_pluto_capture_fast_handoff_3():
    capture_path = CAPTURES / "fast-handoff-3/packets.jsonl"
    if not capture_path.exists():
        raise SkipTest("Scenario 3: fast-handoff-3/packets.jsonl not present")

    # Load real captured countdown=7 handoff window (2479.5 MHz -> 2469.5 MHz, ss 10.50M..10.96M)
    raw_pkts = []
    with capture_path.open() as f:
        for line in f:
            o = json.loads(line)
            if o.get("header_errors", 0) != 0:
                continue
            ss = o["sample_start"]
            if ss < 10_500_000:
                continue
            if ss > 10_960_000:
                break
            code = mhz_to_code(o["channel"])
            body = bytes.fromhex(o["after_sync_hex"])
            if o["family"] == "audio" and len(body) >= 208:
                raw_pkts.append((ss, "audio", code, body[:208]))
            elif o["family"] == "control" and len(body) >= 8 and body[0] == 0 and body[2:4] == b"\xab\xef":
                raw_pkts.append((ss, "adv", code, body[:8]))

    # Sort strictly by RF sample_start (packets.jsonl logs control & audio from separate passes)
    raw_pkts.sort(key=lambda x: x[0])
    s0 = raw_pkts[0][0]

    sim = FirmwareSim()
    # Pre-seed an initial 2479.5 MHz (0x0F) Advertisement during cold search (search slot 1 = 0x0F at 90..180 ms)
    t_cold_adv = 105_000
    sim.schedule_rf(t_cold_adv, 0x0F, CTRL_SYNC_ID, build_advertisement(0x0F, 0x0F, 0x05), rssi=0xA0)

    t_base_us = t_cold_adv + 702
    for ss, kind, code, body in raw_pkts:
        t_us = t_base_us + int(round((ss - s0) / 4.0))  # 4 MS/s => 4 samples/us
        sid = CTRL_SYNC_ID if kind == "adv" else AUDIO_SYNC_ID
        sim.schedule_rf(t_us, code, sid, body, rssi=0xA2)

    t_end_us = t_base_us + int(round((raw_pkts[-1][0] - s0) / 4.0)) + 15_000
    sim.run_until(t_end_us)

    assert sim.lib.sim_get_tuned_chn() == code_to_chn(0x07), "Did not follow real PlutoSDR hop to 2469.5 MHz!"
    txs = sim.rf_tx_packets()
    assert len(txs) == 3, f"Expected 3 feedback replies across real handoff, got {len(txs)}"
    for tx in txs:
        assert verify_feedback_packet(tx["payload"])

    sim.lib.sim_send_uart_char(ord("s"))
    sim.run_until(t_end_us + 3_000)
    log = sim.uart_log()
    assert "ch=0x07(2469.5M)" in log and "hop=1" in log, log
    status_line = [ln.strip() for ln in log.strip().splitlines() if ln.strip().startswith("[WS9523DL]")][-1]
    print(f"[PASS] Scenario 3: Real PlutoSDR countdown=7 handoff (2479.5->2469.5 MHz) -> {status_line}")


def test_real_pluto_kick_dropout_24bit():
    frames_path = CAPTURES / "kick-dropout-1/frames.json"
    if not frames_path.exists():
        raise SkipTest("Scenario 4: kick-dropout-1/frames.json not present")

    all_frames = [
        f for f in json.loads(frames_path.read_text())["frames"]
        if not f.get("header_errors")
    ]
    # Slice frames 260..370: real music kick drum peaks spanning -46,926 .. +48,138 (> 16-bit signed!)
    window = sorted(all_frames[260:370], key=lambda f: f["sample_start"])
    first_hdr = next(
        f for f in window
        if len(bytes.fromhex(f["after_sync_hex"])) >= 208
        and bytes.fromhex(f["after_sync_hex"])[12:32] == bytes(20)
    )
    s0 = first_hdr["sample_start"]
    window = [f for f in window if f["sample_start"] >= s0]

    sim = FirmwareSim()
    # Real soundbar TDMA geometry: Advertisement precedes Audio Header by 702 us (t_slot = +4,298 us)
    t_adv = 20_000
    t_base_us = t_adv + 702
    events = [(t_adv, 0x07, CTRL_SYNC_ID, build_advertisement(0x07, 0x07, 0x05))]
    for f in window:
        body = bytes.fromhex(f["after_sync_hex"])[:208]
        if len(body) < 208:
            continue
        t_us = t_base_us + int(round((f["sample_start"] - s0) / 4.0))
        events.append((t_us, 0x07, AUDIO_SYNC_ID, body))
    for b_idx in (1, 2, 3):
        events.append((t_adv + b_idx * 80_000, 0x07, CTRL_SYNC_ID, build_advertisement(0x07, 0x07, 0x05)))
    events.sort(key=lambda e: e[0])
    for t_us, ch_c, sid, body in events:
        sim.schedule_rf(t_us, ch_c, sid, body, rssi=0xA5)

    t_end_us = t_base_us + int(round((window[-1]["sample_start"] - s0) / 4.0)) + 25_000
    sim.run_until(t_end_us)

    # Build reference 24-bit samples from CRC-valid header pairs in the same window
    valid_hdrs = []
    for i, f in enumerate(window):
        b = bytes.fromhex(f["after_sync_hex"])[:208]
        if len(b) == 208 and b[12:32] == bytes(20) and b[10] <= 7:
            if wis_crc16_air(b, 12) == int.from_bytes(b[8:10], "big"):
                pkt_b = None
                if i + 1 < len(window):
                    nb = bytes.fromhex(window[i + 1]["after_sync_hex"])[:208]
                    dt_us = (window[i + 1]["sample_start"] - f["sample_start"]) / 4.0
                    if len(nb) == 208 and nb[12:32] != bytes(20) and 850 <= dt_us <= 1250:
                        pkt_b = nb
                valid_hdrs.append((b, pkt_b))

    c0 = int.from_bytes(valid_hdrs[0][0][:4], "big")
    ref = {}
    for pkt_a, pkt_b in valid_hdrs:
        c = int.from_bytes(pkt_a[:4], "big")
        phase = pkt_a[10]
        group_S = int(round(((c - c0 + 2**31) % 2**32 - 2**31) / 2000.0))
        for w in range(40):
            sa = int.from_bytes(pkt_a[32 + 4 * w + 1 : 32 + 4 * w + 4], "big", signed=True)
            if pkt_b is not None:
                boff = 4 * (w - 4) if w >= 4 else (144 + 4 * w)
                sb = int.from_bytes(pkt_b[boff + 1 : boff + 4], "big", signed=True)
                if sa != sb:
                    continue
            else:
                if w >= 4:
                    continue
                sar = int.from_bytes(pkt_a[192 + 4 * w + 1 : 192 + 4 * w + 4], "big", signed=True)
                if sa != sar:
                    continue
            ref[sample_index(group_S, phase, w)] = sa

    # Collect all contiguous runs >= 120 samples (PlutoSDR capture itself had brief USB gaps)
    runs = []
    cur = []
    for idx in range(120, max(ref) - 64):
        if idx in ref:
            cur.append(ref[idx])
        else:
            if len(cur) >= 120:
                runs.append(cur)
            cur = []
    if len(cur) >= 120:
        runs.append(cur)

    total_checked = 0
    global_min = 0
    global_max = 0
    left, right = sim.i2s_samples()
    for run in runs:
        # Trim 32-sample (4 ms) clickless crossfade recovery margin after a PlutoSDR USB dropout
        core = run[32:-2]
        anchor = core[:16]
        pos = next((i for i in range(len(left) - len(core)) if left[i : i + 16] == anchor), None)
        assert pos is not None, "Could not align real PlutoSDR kick-dropout-1 run in firmware I2S!"
        assert left[pos : pos + len(core)] == core, "24-bit mismatch on real PlutoSDR kick-dropout-1!"
        assert right[pos : pos + len(core)] == core
        total_checked += len(core)
        global_min = min(global_min, min(core))
        global_max = max(global_max, max(core))

    assert total_checked >= 600 and global_max > 48000 and global_min < -46000
    print(
        f"[PASS] Scenario 4: Real PlutoSDR loud kick capture (kick-dropout-1, "
        f"range [{global_min}..+{global_max}] counts > 16-bit) -> "
        f"{total_checked}/{total_checked} 24-bit I2S samples bit-exact (0 LSB error)"
    )


def test_rf_pop_and_dropout_immunity():
    sim = FirmwareSim()

    def signal_fn(idx: int) -> int:
        return int(
            round(
                58000.0 * math.sin(2.0 * math.pi * 80.0 * idx / 8000.0)
                + 2000.0 * math.sin(2.0 * math.pi * 53.0 * idx / 8000.0)
            )
        )

    t_adv0 = 20_000
    sim.schedule_rf(t_adv0, 0x07, CTRL_SYNC_ID, build_advertisement(0x07, 0x07, 0x05), rssi=0xA4)

    t_slot0 = t_adv0 + 702
    c0 = 0x2000_0000
    rel = (c0 // 16000) % 8

    for n in range(36):
        t_a = t_slot0 + n * 5000
        group_S = n * 40
        counter = (c0 + n * 80000) & 0xFFFFFFFF
        phase = ((counter // 16000) - rel) % 8
        pkt_a, pkt_b = build_audio_pair(group_S, counter, phase, 0x00000088, signal_fn)

        if n == 6:
            # Bug A: Packet B missed, and Packet A middle payload w=20 corrupted to +8,388,607 (0 dBFS)
            # while header CRC and 4/4 tail repeat [192..207] remain 100% intact!
            bad_a = bytearray(pkt_a)
            bad_a[32 + 4 * 20 : 32 + 4 * 21] = pack_word32(8388607)
            sim.schedule_rf(t_a, 0x07, AUDIO_SYNC_ID, bytes(bad_a), rssi=0xA6)
        elif n == 11:
            # Bug B: Valid Packet A followed by all-zero false Packet B (int_rep_ok==12, overlap_ok==0)
            sim.schedule_rf(t_a, 0x07, AUDIO_SYNC_ID, pkt_a, rssi=0xA6)
            sim.schedule_rf(t_a + 1005, 0x07, AUDIO_SYNC_ID, bytes(208), rssi=0xA6)
        elif n == 16:
            # Bug C: 16-bit header CRC false positive on bit-17 counter flip (preserves (c//16000 - phase)%8!)
            # carrying full-scale +8,388,607 payload spikes in both A and B!
            bad_c = counter ^ 0x0002_0000
            bad_a, bad_b = build_audio_pair(group_S, bad_c, phase, 0x00000088, lambda _i: 8388607)
            sim.schedule_rf(t_a, 0x07, AUDIO_SYNC_ID, bad_a, rssi=0xA6)
            sim.schedule_rf(t_a + 1005, 0x07, AUDIO_SYNC_ID, bad_b, rssi=0xA6)
        elif 21 <= n <= 23:
            # Bug D: 3-slot (15 ms, > 4-sample) complete RF dropout across high-amplitude 80 Hz bass swing
            pass
        else:
            sim.schedule_rf(t_a, 0x07, AUDIO_SYNC_ID, pkt_a, rssi=0xA6)
            sim.schedule_rf(t_a + 1005, 0x07, AUDIO_SYNC_ID, pkt_b, rssi=0xA6)

        if n in (15, 31):
            sim.schedule_rf(t_a + 4298, 0x07, CTRL_SYNC_ID, build_advertisement(0x07, 0x07, 0x05), rssi=0xA8)

    sim.run_until(t_slot0 + 38 * 5000)
    left, right = sim.i2s_samples()
    assert left == right[: len(left)] or left[:-1] == right[: len(left) - 1]

    peak = max(abs(x) for x in left)
    max_step = max(abs(b - a) for a, b in zip(left, left[1:]))
    assert peak <= 60500, f"Full-scale pop leaked into I2S output: peak={peak}!"
    assert max_step <= 4800, f"Discontinuous pop/step in I2S output: max_step={max_step}!"

    # Verify post-dropout recovery returns to 0-LSB bit-exact 24-bit passthrough (idx 1000..1320)
    post_ref = [signal_fn(i) for i in range(1000, 1320)]
    pos = next((i for i in range(len(left) - len(post_ref)) if left[i : i + 16] == post_ref[:16]), None)
    assert pos is not None and left[pos : pos + len(post_ref)] == post_ref, "Post-dropout stream lost bit-exact alignment!"
    print(
        f"[PASS] Scenario 5: Pop immunity verified (0 dBFS single-copy spike, all-zero Packet B, "
        f"CRC-aliased counter flip & 15 ms dropout) -> peak={peak}, max_step={max_step}, post-dropout 0-LSB exact"
    )


def test_swd_feedback():
    from feedback import encode, symbols
    bank, base = symbols()
    sim = FirmwareSim()
    write = sim.lib.sim_write_sram
    write.argtypes = [ctypes.c_uint32, ctypes.c_char_p, ctypes.c_uint32]
    write.restype = ctypes.c_int
    first = bytes(range(16))
    second = bytes(range(240, 256))
    default = bytes(16)  # No audio slots for background samples in this scenario.
    expected = [bytes(16)] * 5 + [default, first, first, second, default]
    delays = []
    for i, vector in enumerate(expected):
        t = 20000 + i * 80000
        sim.schedule_rf(t, 7, CTRL_SYNC_ID, build_advertisement(7, 7, 5))
        sim.run_until(t - 1000)
        if i == 6:
            assert write(base + 20, encode(first), 20) == 0
            assert write(bank, bytes([1]), 1) == 0
        if i == 7:
            assert write(base + 40, encode(second), 20) == 0
        if i == 8:
            assert write(bank, bytes([2]), 1) == 0
        if i == 9:
            assert write(bank, bytes([0]), 1) == 0
        sim.run_until(t + 1000)
        packets = sim.rf_tx_packets()
        assert len(packets) == i + 1
        pkt = packets[-1]
        fb = pkt["payload"]
        assert verify_feedback_packet(fb)
        assert fb[7] == 0  # No audio token has arrived during this mailbox test.
        assert bytes(fb[(6+k) ^ 3] for k in range(16)) == vector
        delays.append(pkt["preamble_us"] - t)
    print("Feedback delays (us)", delays)
    assert all(295 <= d <= 310 for d in delays)
    print("[PASS] Scenario 6: SWD staging, bank switching, table order, CRC and restore")


def test_isolated_recovery():
    # One A-only fragment inside a 55 ms hole. Its four repeated samples
    # are eight positions apart, beyond the four-sample interpolation limit.
    for phase in range(8):
        sim = FirmwareSim()
        sim.schedule_rf(20000, 7, CTRL_SYNC_ID, build_advertisement(7, 7, 5))
        for n in range(40):
            t = 20702 + n * 5000
            if n in (15, 31):
                sim.schedule_rf(t + 4298, 7, CTRL_SYNC_ID, build_advertisement(7, 7, 5))
            if 10 <= n <= 20 and n != 16:
                continue
            a, b = build_audio_pair(n * 40, 0x20000000 + n * 80000, (n * 5 + phase) % 8,
                                    0x88, lambda i: round(60000 * math.sin(2 * math.pi * 75 * i / 8000)))
            sim.schedule_rf(t, 7, AUDIO_SYNC_ID, a)
            if n != 16:
                sim.schedule_rf(t + 1005, 7, AUDIO_SYNC_ID, b)
        sim.run_until(225000)
        assert not sim.lib.sim_get_i2s_format_errors()
        left, right = sim.i2s_samples()
        for samples in (left, right):
            assert max(map(abs, samples[400:600])) > 59000
            assert not any(samples[780:1040]), phase
            assert max(map(abs, samples[1250:1500])) > 59000
    print("[PASS] Scenario 7: Isolated returns during starvation in all eight phases")


def test_matching_spikes():
    # A and B have identical bad 24-bit values at w20. All repeat checks pass.
    def run(mask, sustained=False):
        sim = FirmwareSim()
        sim.schedule_rf(20000, 7, CTRL_SYNC_ID, build_advertisement(7, 7, 5))
        mid = sample_index(8 * 40, 0, 20)

        def tone(i):
            if sustained and mid <= i < mid + 6:
                return 2000000
            return round(53000 * math.sin(2 * math.pi * 71 * i / 8000))

        for n in range(24):
            t = 20702 + n * 5000
            a, b = build_audio_pair(n * 40, 0x20000000 + n * 80000, n * 5 % 8, 0x88, tone)
            if n == 8:
                a, b = bytearray(a), bytearray(b)
                a[32 + 4 * 20 + 1] ^= mask
                b[4 * (20 - 4) + 1] ^= mask
            sim.schedule_rf(t, 7, AUDIO_SYNC_ID, bytes(a))
            sim.schedule_rf(t + 1004, 7, AUDIO_SYNC_ID, bytes(b))
        sim.run_until(140000)
        assert not sim.lib.sim_get_i2s_format_errors()
        return sim.i2s_samples()[0]

    clean = run(0)
    for mask in (0x80, 0x40, 0x20, 0x10):
        y = run(mask)
        assert len(y) == len(clean)
        assert max(abs(v - ref) for v, ref in zip(y, clean)) < 100
        assert sum(v != ref for v, ref in zip(y, clean)) <= 1
    assert run(0, True).count(2000000) == 6
    print("[PASS] Scenario 8: Correlated high-bit spikes bridged, sustained step preserved")


def test_spike_counter():
    sim = FirmwareSim()
    sim.schedule_rf(20000, 7, CTRL_SYNC_ID, build_advertisement(7, 7, 5))
    for n in range(36):
        t = 20702 + n * 5000
        a, b = build_audio_pair(n * 40, 0x20000000 + n * 80000, n * 5 % 8,
                                0x88, lambda i: round(53000 * math.sin(2 * math.pi * 71 * i / 8000)))
        # A-only corruption creates a normal hole. Two later matching corruptions
        # reach the guard. A repeated status read must preserve the count.
        if n in (3, 12, 21):
            a, b = bytearray(a), bytearray(b)
            mask = 0x40 if n == 21 else 0x80
            a[32 + 4 * 20 + 1] ^= mask
            if n != 3:
                b[4 * (20 - 4) + 1] ^= mask
        sim.schedule_rf(t, 7, AUDIO_SYNC_ID, bytes(a))
        sim.schedule_rf(t + 1004, 7, AUDIO_SYNC_ID, bytes(b))
    for t, key, expected in [(66000, "s", 0), (111000, "S", 1),
                             (156000, "s", 2), (191000, "s", 2)]:
        sim.run_until(t)
        sim.lib.sim_send_uart_char(ord(key))
        sim.run_until(t + 4000)
        reports = [line for line in sim.uart_log().splitlines() if "pcm24:" in line]
        assert reports[-1].endswith(f" spk={expected} req=0"), reports
        if expected == 0:
            assert " int=0 " not in reports[-1], reports
    assert len(reports) == 4
    print("[PASS] Scenario 9: UART spk=0,1,2,2 with one ordinary hole and two spikes")


def test_spikes_next_to_holes():
    # Pair 8, word 20 de-interleaves between pair 8 w36 and pair 9 w12.
    # A-only errors at the neighbors leave ordinary holes. Check the same
    # dropout pattern both with and without a matching spike in A and B.
    neighbors = {-1: (8, 36), 1: (9, 12), 2: (8, 28), 3: (9, 20), 4: (8, 12)}
    for holes in [(-1,), (1,), (-1, 1), (1, 2, 3, 4)]:
        for mask in (0, 0x80, 0x40):
            sim = FirmwareSim()
            sim.schedule_rf(20000, 7, CTRL_SYNC_ID, build_advertisement(7, 7, 5))
            for n in range(24):
                t = 20702 + n * 5000
                a, b = build_audio_pair(n * 40, 0x20000000 + n * 80000, n * 5 % 8, 0x88,
                                        lambda i: round(53000 * math.sin(2 * math.pi * 71 * i / 8000)))
                a, b = bytearray(a), bytearray(b)
                if n == 8:
                    a[32 + 4 * 20 + 1] ^= mask
                    b[4 * (20 - 4) + 1] ^= mask
                for delta in holes:
                    frame, w = neighbors[delta]
                    if n == frame:
                        assert sample_index(n * 40, n * 5 % 8, w) == sample_index(320, 0, 20) + delta
                        a[32 + 4 * w + 1] ^= 1
                sim.schedule_rf(t, 7, AUDIO_SYNC_ID, bytes(a))
                sim.schedule_rf(t + 1004, 7, AUDIO_SYNC_ID, bytes(b))
            sim.run_until(140000)
            sim.lib.sim_send_uart_char(ord('s'))
            sim.run_until(144000)
            assert not sim.lib.sim_get_i2s_format_errors()
            left, right = sim.i2s_samples()
            # A fixed stop time can fall between left and right interrupts.
            assert len(left) - len(right) in (0, 1)
            assert left[:len(right)] == right and max(map(abs, left)) > 52000
            assert max(abs(x - y) for x, y in zip(left, left[1:])) < 4000, (holes, mask)
            assert sim.uart_log().strip().endswith(f" spk={int(bool(mask))} req=0"), (holes, mask)
    print("[PASS] Scenario 10: Spikes bordering holes rejected exactly once, ordinary gaps uncounted")


def test_feedback_echo():
    sim = FirmwareSim()
    sim.schedule_rf(20000, 7, CTRL_SYNC_ID, build_advertisement(7, 7, 5))
    # Vary token independently of the interleaver phase and feedback table.
    # A bad CRC on the last header of period 3 must leave the preceding token.
    tokens = [2, 2, 6, 5, 0, 4, 1, 7, 3, 0]
    for n in range(16 * len(tokens)):
        t = 20702 + n * 5000
        period, slot = divmod(n, 16)
        a, b = build_audio_pair(n * 40, 0x20000000 + n * 80000, n * 5 % 8, 0x88, lambda i: 0)
        a = bytearray(a)
        a[11] = tokens[period]
        a[8:10] = wis_crc16_air(a, 12).to_bytes(2, "big")
        if period == 3 and slot == 15:
            a[11] ^= 1
        sim.schedule_rf(t, 7, AUDIO_SYNC_ID, bytes(a))
        sim.schedule_rf(t + 1004, 7, AUDIO_SYNC_ID, b)
        if slot == 15:
            sim.schedule_rf(t + 4298, 7, CTRL_SYNC_ID, build_advertisement(7, 7, 5))
    sim.run_until(20000 + 80000 * len(tokens) + 2000)
    txs = sim.rf_tx_packets()
    assert [tx["payload"][7] for tx in txs] == [0] + [v << 3 for v in tokens], txs
    for i, tx in enumerate(txs):
        assert verify_feedback_packet(tx["payload"])
        assert 295 <= tx["preamble_us"] - (20000 + 80000 * i) <= 310
    assert not sim.lib.sim_get_i2s_format_errors()
    print("[PASS] Scenario 11: Feedback echoes all eight tokens, holds on CRC error and wraps")


def test_off_channel():
    # 07 stays the audio carrier. Each 20 ms, answer the next captured
    # control carrier. Missed/invalid/late visits must return for A.
    for fault in ("none", "crc", "rr", "missing", "late", "missing-B"):
        sim = FirmwareSim()
        t0 = 20000
        sim.schedule_rf(t0, 7, CTRL_SYNC_ID, build_advertisement(7, 7, 9))
        expected = [(t0, 7, 0)]
        for n in range(64):
            t = t0 + 702 + 5000 * n
            a, b = build_audio_pair(40*n, 0x20000000+n*80000, n*5%8, 0x77,
                                    lambda i: round(53000 * math.sin(2*math.pi*71*i/8000)))
            sim.schedule_rf(t, 7, AUDIO_SYNC_ID, a)
            bad = n == 7 and fault != "none"
            if not (bad and fault == "missing-B"):
                sim.schedule_rf(t + 1004, 7, AUDIO_SYNC_ID, b)
            if n % 4 == 3:
                rr = (8 + n) & 15
                body = bytearray(build_advertisement(7, 3 if bad and fault == "rr" else rr, 9))
                if bad and fault == "crc":
                    body[4] ^= 1
                if not (bad and fault == "missing"):
                    when = t + (4440 if bad and fault == "late" else 4298)
                    sim.schedule_rf(when, rr, CTRL_SYNC_ID, bytes(body))
                if not bad:
                    expected.append((t + 4298, rr, a[11] << 3))
        sim.run_until(t0 + 321000)
        txs = sim.rf_tx_packets()
        assert len(txs) == len(expected), (fault, len(txs), len(expected))
        for tx, (t, rr, state) in zip(txs, expected):
            assert tx["chn"] == code_to_chn(rr) and verify_feedback_packet(tx["payload"])
            assert 290 <= tx["preamble_us"] - t <= 315
            assert tx["payload"][7] == state
        sim.lib.sim_send_uart_char(ord("s"))
        sim.run_until(t0 + 325000)
        log = sim.uart_log()
        assert "ch=0x07" in log and "hop=0 " in log, log
        assert ("hdr=64/63 " if fault == "missing-B" else "hdr=64/64 ") in log, log
        assert " stv=0 " in log and " ovr=0 " in log and not sim.lib.sim_get_i2s_format_errors()
    print("[PASS] Scenario 12: Four carriers, CRC, RR, timeout, late beacon and missing B")


def test_background_rssi():
    from feedback import encode, symbols
    bank, base = symbols()
    sim = FirmwareSim()
    write = sim.lib.sim_write_sram
    write.argtypes = [ctypes.c_uint32, ctypes.c_char_p, ctypes.c_uint32]
    write.restype = ctypes.c_int
    set_level = sim.lib.sim_set_background_rssi
    set_level.argtypes = [ctypes.c_uint8, ctypes.c_uint8]
    set_level.restype = None
    levels = bytes(range(0x31, 0x41))
    forced = bytes(range(0xA1, 0xB1))
    for code, value in enumerate(levels):
        set_level(code_to_chn(code), value)
    t0 = 20000
    sim.schedule_rf(t0, 7, CTRL_SYNC_ID, build_advertisement(7, 7, 9), rssi=0xEB)
    for n in range(64):
        t = t0 + 702 + 5000 * n
        a, b = build_audio_pair(40*n, 0x20000000+n*80000, n*5%8, 0x77, lambda i: 17)
        sim.schedule_rf(t, 7, AUDIO_SYNC_ID, a, rssi=0xEC)
        sim.schedule_rf(t + 1004, 7, AUDIO_SYNC_ID, b, rssi=0xED)
        rr = (8 + n) & 15
        # Beacons are present on codes other than the four we answer.
        if rr:
            sim.schedule_rf(t + 4298, rr, CTRL_SYNC_ID, build_advertisement(7, rr, 9), rssi=0xEE)
    sim.run_until(t0 + 161000)
    assert write(base + 20, encode(forced), 20) == 0
    assert write(bank, bytes([1]), 1) == 0
    updated = bytearray(levels)
    updated[11] = 0x79
    set_level(code_to_chn(11), updated[11])
    sim.run_until(t0 + 241000)
    assert write(bank, bytes([0]), 1) == 0
    sim.run_until(t0 + 321000)
    txs = sim.rf_tx_packets()
    assert len(txs) == 17, len(txs)
    for i, tx in enumerate(txs):
        fb = tx["payload"]
        assert verify_feedback_packet(fb)
        assert tx["chn"] == code_to_chn((7 + 4*i) % 16)
        actual = bytes(fb[(6+c) ^ 3] for c in range(16))
        expected = bytes(16) if i < 5 else levels if i < 9 else forced if i < 13 else updated
        assert actual == expected, (i, actual.hex(), expected.hex())
        assert 290 <= tx["preamble_us"] - t0 - 20000*i <= 315
    assert not sim.lib.sim_get_i2s_format_errors()
    print("[PASS] Scenario 13: All 16 background levels in code order, packet RSSI excluded, live scan under SWD override")


def test_feedback_pulse():
    from feedback import pulse_word, symbols
    _, _, slot = symbols(with_pulse=True)
    for args in ((0, 1), (16, 1), (7, 0x11), (7, 2)):
        try:
            pulse_word(*args)
        except ValueError:
            continue
        raise AssertionError(args)
    for target in range(1, 16):
        for flag in (0x00, 0x01, 0x10):
            sim = FirmwareSim()
            write = sim.lib.sim_write_sram
            write.argtypes = [ctypes.c_uint32, ctypes.c_char_p, ctypes.c_uint32]
            write.restype = ctypes.c_int
            t0 = 20000
            sim.schedule_rf(t0, 7, CTRL_SYNC_ID, build_advertisement(7, 7, 9))
            expected = [(t0, 7, 0, 0)]
            # Arm at the start of the third sweep. Its target beacon has a
            # bad CRC. Only the next valid match may carry the pulse.
            for n in range(80):
                t = t0 + 702 + 5000*n
                a, b = build_audio_pair(40*n, 0x20000000+n*80000, n*5%8, 0x77, lambda i: 17)
                sim.schedule_rf(t, 7, AUDIO_SYNC_ID, a)
                sim.schedule_rf(t+1004, 7, AUDIO_SYNC_ID, b)
                rr = (8+n) & 15
                if not rr:
                    continue
                ad = bytearray(build_advertisement(7, rr, 9))
                pulse = rr == target and n//16 == 3
                if rr == target and n//16 == 2:
                    ad[4] ^= 1
                elif rr%4 == 3 or pulse:
                    expected.append((t+4298, rr, a[11]<<3, flag if pulse else 0))
                sim.schedule_rf(t+4298, rr, CTRL_SYNC_ID, bytes(ad))
            sim.run_until(t0+160500)
            assert write(slot, pulse_word(target, flag).to_bytes(2, "little"), 2) == 0
            sim.run_until(t0+401000)
            txs = sim.rf_tx_packets()
            assert len(txs) == len(expected), (target, flag, len(txs), len(expected))
            for tx, (t, rr, state, value) in zip(txs,expected):
                fb = tx["payload"]
                assert tx["chn"] == code_to_chn(rr) and 290 <= tx["preamble_us"]-t <= 315
                assert len(fb)==24 and fb[:4]==bytes(4) and fb[6:8]==bytes([value,state])
                assert wis_crc16_air(fb,24) == int.from_bytes(fb[20:22],"big")
            sim.lib.sim_send_uart_char(ord("s"))
            sim.run_until(t0+405000)
            log = sim.uart_log()
            assert "hdr=80/80 " in log and "hop=0 " in log and " stv=0 " in log, log
            assert not sim.lib.sim_get_i2s_format_errors()
    print("[PASS] Scenario 14: Single reply on each RR, rejected bad CRC, sham and both flags, no missed audio")



def check_silent_windows():
    # Acquire on RR 07. Sweep the entire nonzero code space, including
    # wraparound to 01..06 and a same-carrier beacon one full sweep later.
    for cc in range(1, 16):
        first = 20000 + (((cc - 7) & 15) or 16) * 5000
        for resume in (False, True):
            sim = FirmwareSim()
            sim.schedule_rf(20000, 7, CTRL_SYNC_ID, build_advertisement(cc, 7, 9))
            # Drop the first beacon. The next A starts only 702 us later.
            if resume:
                a, b = build_audio_pair(0, 0x20000000, 0, 0x77, lambda i: 17)
                sim.schedule_rf(first + 702, cc, AUDIO_SYNC_ID, a)
                sim.schedule_rf(first + 1706, cc, AUDIO_SYNC_ID, b)
                sim.run_until(first + 5000)
                sim.lib.sim_send_uart_char(ord("s"))
                sim.run_until(first + 9000)
                assert "hdr=1/1 " in sim.uart_log(), (cc, sim.uart_log())
            else:
                second = first + 80000
                sim.schedule_rf(second, cc, CTRL_SYNC_ID, build_advertisement(cc, cc, 9))
                sim.run_until(second + 2000)
                replies = sim.rf_tx_packets()
                assert len(replies) == 2, (cc, replies)
                assert replies[1]["chn"] == code_to_chn(cc)
                assert 290 <= replies[1]["preamble_us"] - second <= 315, (cc, replies)


def exercise_auto_hop(announcement, countdown, miss_first=False):
    # 07 suffers short loss, recovers, then remains poor. Ignore one
    # request, then move to 0B with valid beacons but no further audio.
    sim = FirmwareSim()
    sim.schedule_rf(20000, 7, CTRL_SYNC_ID, build_advertisement(7, 7, 9))
    for n in range(4000):
        t = 20702 + n * 5000
        rr = (8 + n) & 15
        poor = t < 2700000 or t > 4040000
        if t < announcement + countdown * 5000 and not (poor and n % 8 < 3):
            a, b = build_audio_pair(40*n, 0x20000000+n*80000, n*5%8, 0x77, lambda i: 17)
            sim.schedule_rf(t, 7, AUDIO_SYNC_ID, a)
            sim.schedule_rf(t + 1004, 7, AUDIO_SYNC_ID, b)
        if rr % 4 == 3:
            at = t + 4298
            cc = 7 if at < announcement else 11
            ss = 9 | (countdown << 4) if at == announcement else 9
            if miss_first and at == 11240000:
                continue
            sim.schedule_rf(at, rr, CTRL_SYNC_ID, build_advertisement(cc, rr, ss))

    sim.run_until(19990000)
    pulses = []
    for tx in sim.rf_tx_packets():
        fb = tx["payload"]
        if fb[6]:
            assert fb[6] == 0x10 and wis_crc16_air(fb,24) == int.from_bytes(fb[20:22],"big")
            pulses.append(tx["preamble_us"])
    assert len(pulses) == 3, (pulses, sim.uart_log())
    for us, sec in zip(pulses, (7, 11, 15)):
        assert sec*1000000 <= us < sec*1000000 + 100000, (pulses, sim.uart_log())
        assert 290 <= us % 5000 <= 315, pulses
    sim.lib.sim_send_uart_char(ord('s'))
    sim.run_until(19994000)
    log = sim.uart_log()
    assert "ch=0x0B" in log and "hop=1 " in log and " req=3" in log, log
    assert not sim.lib.sim_get_i2s_format_errors()
    # RR 03 at 11.20 s, RR 0B at 11.24 s, then every 80 ms.
    expected = 11320000 if miss_first else 11240000
    reply = next(tx for tx in sim.rf_tx_packets() if tx["preamble_us"] >= 11240000)
    assert reply["chn"] == code_to_chn(11) and 290 <= reply["preamble_us"] - expected <= 315, reply
    return pulses


def test_auto_hop():
    check_silent_windows()
    exercise_auto_hop(11240000, 0)  # Immediate announcement on RR 0B.
    exercise_auto_hop(11200000, 4)  # Countdown on RR 03, 40 ms before RR 0B.
    exercise_auto_hop(11200000, 4, miss_first=True)
    print("[PASS] Scenario 15: Recovery, ignored request, silent landings and lost first beacon")


def test_auto_hop_inhibit():
    # Keep losing audio for four seconds each while muted and under SWD
    # table override. Only three fresh bad windows on live RSSI may count.
    from feedback import symbols
    bank, _ = symbols()
    sim = FirmwareSim()
    write = sim.lib.sim_write_sram
    write.argtypes = [ctypes.c_uint32, ctypes.c_char_p, ctypes.c_uint32]
    write.restype = ctypes.c_int
    sim.schedule_rf(20000, 7, CTRL_SYNC_ID, build_advertisement(7, 7, 9))
    for n in range(2500):
        t = 20702 + n * 5000
        if n % 8 >= 3:
            mode = 0x88 if t < 4350000 else 0x77
            a, b = build_audio_pair(40*n, 0x20000000+n*80000, n*5%8, mode, lambda i: 17)
            sim.schedule_rf(t, 7, AUDIO_SYNC_ID, a)
            sim.schedule_rf(t + 1004, 7, AUDIO_SYNC_ID, b)
        if n % 4 == 3:
            rr = (8 + n) & 15
            sim.schedule_rf(t+4298, rr, CTRL_SYNC_ID, build_advertisement(7, rr, 9))
    sim.run_until(4300000)
    assert write(bank, bytes([1]), 1) == 0
    sim.run_until(8300000)
    assert write(bank, bytes([0]), 1) == 0
    sim.run_until(12400000)
    pulses = [tx for tx in sim.rf_tx_packets() if tx["payload"][6]]
    assert len(pulses) == 1 and pulses[0]["payload"][6] == 0x10, pulses
    assert 11000000 <= pulses[0]["preamble_us"] < 11100000, pulses
    assert not sim.lib.sim_get_i2s_format_errors()
    print("[PASS] Scenario 16: No automatic requests in 0x88 or under SWD table override")


def main():
    if not __debug__:
        sys.exit("Run the simulator with Python assertions enabled")
    scenarios = (
        test_boot_clocks_and_test_tone,
        test_quiet_24bit_bass_hop_and_mute,
        test_real_pluto_capture_fast_handoff_3,
        test_real_pluto_kick_dropout_24bit,
        test_rf_pop_and_dropout_immunity,
        test_swd_feedback,
        test_isolated_recovery,
        test_matching_spikes,
        test_spike_counter,
        test_spikes_next_to_holes,
        test_feedback_echo,
        test_off_channel,
        test_background_rssi,
        test_feedback_pulse,
        test_auto_hop,
        test_auto_hop_inhibit,
    )
    skipped = 0
    for scenario in scenarios:
        try:
            scenario()
        except SkipTest as exc:
            skipped += 1
            print(f"[SKIP] {exc}")
    print(f"\nFirmware emulation: {len(scenarios)-skipped} passed, {skipped} skipped.")


if __name__ == "__main__":
    main()
