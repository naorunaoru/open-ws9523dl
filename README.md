# open-ws9523dl

Replacement firmware for the **Wisvation WS9523DL** 2.4 GHz receiver in the Philips TAB8905 subwoofer. It runs on the onboard Nuvoton M052LBN Cortex-M0 with 8 KiB of APROM and 4 KiB of SRAM. It drives the AMICCOM A7137 radio and Everest ES7144S DAC.

## What changes

- **24-bit audio.** The receiver keeps the soundbar’s signed 24-bit samples at 8 kHz and bypasses the stock 16-bit filter. Clean samples pass through unchanged at unity gain. Concealment, fades, spike rejection and clock corrections can modify individual samples.
- **Clocking.** Synchronized PWM generates 3.072 MHz MCLK and 8 kHz LRCK. SPI0 supplies 1.536 MHz BCK. Single-sample corrections near zero crossings compensate for drift between the two crystals.
- **Loss recovery.** The decoder checks header CRCs and the 5 ms packet grid, requires two matching copies per sample, interpolates gaps of up to four samples and fades across longer dropouts. The [spike guard](#audio-recovery-and-spike-rejection) can reject some matching errors. Audible clicks are still possible.
- **Channel selection.** The receiver reports background levels across 16 tunings. [Sustained starvation](#automatic-channel-requests) triggers a request for the soundbar to select another carrier.

## Build and emulate

Install GNU Make, the Arm GNU bare-metal toolchain (including `arm-none-eabi-nm` and `objcopy`), a host C compiler and Python 3.9 or later. OpenOCD is needed for hardware access only. The reported image size is from `arm-none-eabi-gcc` 16.2.0. Other releases may exceed 8 KiB.

```sh
make -B test
```

This builds the firmware and runs the Cortex-M0, radio and DAC simulator without hardware. A standalone checkout runs 14 scenarios and skips two optional capture replays. To run those too, set `WS9523DL_CAPTURES` to a directory containing `fast-handoff-3/packets.jsonl` and `kick-dropout-1/frames.json`. The recordings are external test fixtures.

To build for a different paired soundbar/subwoofer set, pass your 32-bit control sync ID, 32-bit audio sync ID, and 16-bit discriminator captured over SDR or SPI:

```sh
make -B CTRL_ID=0x91D37F56 AUDIO_ID=0x27DA7F56 DISC=0xABEF
```

You can also override IDs without recompiling by writing four 32-bit words to Data Flash at `0x0001FE00`: `0x57533935` (`"WS95"`), `ctrl_id`, `audio_id`, and `(disc << 16) | (~disc & 0xFFFF)`. Initial over-the-air pairing handshake with an unpaired soundbar is not implemented.

## Flash over SWD

Connect a CMSIS-DAP probe to `SWCLK` (`P4.6`, module castellation `30`), `SWDIO` (`P4.7`, castellation `31`), and `GND` (pin `17`), with the subwoofer board powered on (`3.3 V`). `nRST` is not required.

**Back up any readable firmware and configuration first.** The unlock command erases the chip.

On a factory-locked `M052LBN`, pass `--unlock` once to run `numicro chip_erase` (clears `CONFIG0` to `0xFFFFFFFF`, unlocking SWD and setting `CBS = 11b` so the MCU always boots straight into `APROM` even if a UART adapter holds `RXD0` high):

```sh
./flash_swd.sh --unlock
```

Subsequent updates:

```sh
./flash_swd.sh
```

## Off-channel feedback

After a checked A header and an on-time B reception, the receiver predicts the next control carrier from the most recent checked advertisement and the 5 ms audio grid. It scans codes 00–0F in sequence. It stays for a possible reply on 03, 07, 0B and 0F, spaced 20 ms apart. On other off-channel visits it returns to the audio carrier and re-arms control RX before the beacon unless a one-shot reply is armed for that code. An old timing reference or a pending hop prevents an off-channel visit.

The receiver reads raw A7137 register 0x1E after processing the audio group, at least 140 µs after arming RX and before 4 ms into the slot. The expected beacon starts at 4.298 ms. This targets background energy on the actual tuning. Each successful read replaces one byte in bank 0, indexed by channel code. Under ideal timing a full scan takes 80 ms. Missed measurements retain their previous value, initially zero at boot. There is no averaging or conversion to dBm. The stock table's scale and filtering remain unknown.

Only a checked advertisement with the paired discriminator and matching carrier can elicit a reply. The receiver abandons a late off-channel reply, retunes for the next A on timeout, and processes immediate or scheduled moves using the audio carrier as the reference. UART `ch` tracks that carrier. `hop` counts changes to the audio tuning, including acquisition, and excludes temporary control visits. `adv` and `fb` include all carriers.

## Automatic channel requests

Once per second the foreground loop measures how many samples reached playout using the unsigned change in `n - stv`. Interpolated samples count as delivered. With 8,000 samples expected, **three consecutive seconds with at most 7,200 delivered each** qualify for a single `0x10` in feedback byte 6. The receiver uses its next eligible checked reply on the regular schedule. The soundbar selects the destination. A request or channel change discards the partial second and starts counting again. With continuous loss and regular beacons, a retry takes about 3–4 seconds. No extra scan visits are needed.

Automatic requests use live bank 0 and active mode `0x77`. Startup replies, a pending manual pulse, test tone, a changing destination and a countdown inhibit automatic transmission. Normal pauses do not qualify. If the sub was playing when it moved and the new carrier has beacons but no audio, the shortfall still counts for one escape attempt. Good playout, search or an automatic request clears that exception. If both audio and beacons disappear, the normal 175 ms search timeout applies.

On a silent landing the receiver predicts the next beacon from the carrier of the last checked beacon (RR) and the audio destination (CC). The beacon schedule advances one code every 5 ms, wrapping after 16 codes. For example, an announcement on 03 for destination 0B puts the next two 0B beacons 40 ms and 120 ms after the announcement. If the first is lost, the control window closes 322 µs after its expected start, in time for audio to resume at +702 µs. The receiver can still hear the second beacon before falling back to search.

UART `req` counts automatic replies built since reset, including attempts that might not reach the soundbar. Manual pulses are excluded. Compare with `hop` and `ch` to see whether tuning changed.

### Receiver test results

In a controlled TAB8905 trial, 20 of 21 captured `0x10` replies preceded a change of audio carrier, including 15 of 16 off-channel replies. None of 23 zero controls preceded a move. One additional attempted `0x10` was missing from the capture. The reply carrier does not specify the destination.

In a separate test, three simulated weak seconds prompted a move from 07 to 0F. Actual playout loss on 0F triggered a return to 07. The two countdowns were four seconds apart. UART showed two automatic requests and two hops. The radio capture covered the announcements on 03 and missed the request packets.

## Live feedback experiments over SWD

Run `python3 feedback.py` from this directory with the matching ELF in `build/`. OpenOCD checks the running M052LBN and compares the application bytes to that ELF before accessing the RAM banks. Use `--serial SERIAL` to select a CMSIS-DAP probe. Only run one writer at a time.

### One reply on a selected carrier

Use `--pulse RR FLAG` with hexadecimal arguments. RR selects the beacon carrier (01–0F). The bar chooses the destination. A change of carrier can interrupt audio.

```sh
python3 feedback.py --pulse 0D 00  # control, same visit with byte 6 clear
python3 feedback.py --pulse 0D 01  # bit 0 only
python3 feedback.py --pulse 07 10  # bit 4 only
python3 feedback.py --restore      # cancel pending pulse and select live RSSI
```

The host writes an aligned halfword `(FLAG << 8) | (RR + 1)` to `feedback_pulse`. After the first five startup replies, the receiver consumes it when building the next reply to a checked matching beacon. The active table and token echo are preserved. The next ordinary reply has zero in body byte 6. Entering search cancels a pending command. The host polls for about half a second and clears a timed-out command without retrying. If the host is interrupted, run `--restore`. A cleared word alone cannot confirm transmission.

### Table override

The host takes 16 hex bytes indexed by raw channel code 00 through 0F. The scan order is inferred from stock captures. Code 0B corresponds to 2474.5 MHz. This example supplies a flat 0x48 table except for 0xB0 at 0B, reads it back and restores live measurements.

```sh
python3 feedback.py --table "48 48 48 48 48 48 48 48 48 48 48 b0 48 48 48 48"
python3 feedback.py
python3 feedback.py --restore
```

Bank 0 is the live scan. The host stages overrides in bank 1 or 2 and verifies the inactive bank before selecting it with a single byte. Measurements continue under an override. The override survives link loss until another write, `--restore` or MCU reset. A live read can span an update. The first five replies after entering search always have zero table bytes. The receiver generates the state and CRC itself. Feedback byte 7 is the last accepted audio packet A byte 11 shifted left three places. The receiver starts at zero on entering SEARCH and holds the last valid value on lost packets. The three-bit echo is independent of the table and byte 10 interleaver phase. A readback confirms RAM contents only. Check the RF replies and the soundbar's subsequent advertisements to evaluate a hop.

## Audio recovery and spike rejection

The experimental audio recovery rule keeps fading after starvation when a returning sample has no valid successor in the next five slots. That discarded sample increments `stv`. Short gaps still use the existing interpolation and the playout clock keeps advancing.

The experimental spike guard checks a sample before playout, interpolation or a clock slip can use it. It rejects a step outside [−524288, 524288) counts if the first valid successor in the next five slots returns within [−131072, 131072) counts of the last good value. This covers up to four missing samples before that successor. The normal gap handler bridges or fades the resulting hole using the samples already buffered. The playout delay is unchanged.

A genuine isolated transient can be suppressed. Smaller errors, consecutive corrupt samples and a missing return within the window can still pass. The guard does not measure the DAC or speaker output.

## UART console (`115200 8N1` on `P3.0` / `P3.1`)

The module's 4-pin debug header carries `UART0` at `115200 8N1` and prints link and 24-bit buffer telemetry every 5 seconds:

- `s` — print RF link, channel, hop, packet, and 24-bit I²S ring counters
- `r` — print clock frequencies, detected `GIO2` pin, and 16-channel `A7137` calibration status
- `t` — toggle the internal `62.5 Hz` (`-12 dBFS`) sine self-test tone and print status. The test generator uses a 16-bit quarter-wave table scaled to the 24-bit output. Playback retains full 24-bit precision
- `c` — cycle `ES7144S` Table-1 `MCLK` ratios at `30.720 MHz HCLK` (`3.072 MHz` `384×`, `5.120 MHz` `640×`, `1.024 MHz` `128×`) and print the radio diagnostics
- `h` — print key summary

The `pcm24:` field `spk` counts individual samples invalidated by the spike guard since boot. Read it every five seconds or send `s` or `S`. Reads and stream re-anchors preserve it. MCU reset clears it and the unsigned 32-bit count wraps at 2³². A rejection during lookahead is counted immediately and only once. The same slot may later contribute to `int` (interpolation) or `stv` (starvation). Keep `spk` separate from the sample total. Ordinary losses alone do not increment it.

## Hardware and protocol reference

| Block | `M052LBN` pins | Function |
|---|---|---|
| `A7137` `2 Mbps` FSK | `P0.4` `SCS`, `P0.5..0.7` `SPI1`, `P4.4` `GIO2` (auto-detected), `XTAL2` `16 MHz` → `XO` | 16 RF channels at `2404.5 + 5*k MHz` (`CHN = 9 + 10*k`); `5 ms` TDMA slots (`Packet A` header + 40 samples + 4-sample repeat; `Packet B` 40 samples rotated + 12-sample repeat) de-interleaved across an `8×8` matrix with row stride `[0, 6, 2, 4, 1, 7, 3, 5]`; 24-byte feedback reply `~300 µs` after a checked control advertisement (`80 ms` per carrier); countdown channel hops at `5*N - 1.5 ms` |
| `ES7144S` 24-bit I²S | `P4.2/PWM2` `MCLK` (`3.072 MHz`), `P2.3/PWM3` → `P1.4` `LRCK` (`8.000 kHz`), `P1.7/SPICLK0` `BCK` (`1.536 MHz`), `P1.5/MOSI_0` `SD1` | `P2.3` (`Pin 22`) and `P1.4` (`Pin 47`) are tied on the module PCB so `PWM3` drives hardware `LRCK` while `P1.4` stays high-Z input; 32-bit `SPI0` frames shift 24-bit Philips I²S (`((uint32_t)s24 & 0xFFFFFF) << 7`) identically on Left and Right half-frames |
| Board I/O & SWD | `P1.2` status output, `P3.2` `KEY`, `P3.0/3.1` `UART0`, `P4.6/4.7` `SWD` | `P1.2` toggles at ~2 Hz while unlinked and stays high when linked (8 s timeout). LED2 stayed dark at both levels on the tested board. Its GPIO mapping remains unverified. SWD remains enabled. |
| Footprint | `8,156 / 8,192` B `APROM`, `2,276 / 4,096` B `SRAM` | `1,820` B available for the stack above `.data` + `.bss` |

## Third-party headers

`cmsis/` contains ARM Cortex-M0 CMSIS core headers and Nuvoton `M051` peripheral register definitions under their original permissive licenses (`SPDX-License-Identifier: Apache-2.0` / BSD-3-Clause).
