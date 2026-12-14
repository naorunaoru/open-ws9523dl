# open-ws9523dl

Open replacement firmware for the **Wisvation `WS9523DL`** 2.4 GHz wireless audio receiver module inside the Philips `TAB8905` subwoofer. It runs on the onboard Nuvoton `M052LBN` Cortex-M0 (`8 KB` APROM, `4 KB` SRAM), drives the `AMICCOM A7137` `2 Mbps` FSK transceiver and `Everest ES7144S` 24-bit I²S DAC, and removes the stock firmware's 16-bit fixed-point IIR filter so full signed 24-bit `8.000 kHz` wireless PCM passes straight to the DAC bit-for-bit.

## Why replace the stock firmware

The soundbar transmits full signed 24-bit `8.000 kHz` subwoofer audio over the air (`b1:b3` of each 32-bit payload word), and the subwoofer board uses a 24-bit `ES7144S` DAC. Stock `WS9523DL` receiver firmware truncates and processes incoming audio through a 16-bit fixed-point IIR filter before I²S output, collapsing low-level bass detail (`-70 .. -90 dBFS`) into quantization steps.

`open-ws9523dl` replaces the receiver firmware while keeping the on-air TDMA, channel-hopping, and feedback protocol compatible with the stock soundbar transmitter:

- **Bit-exact 24-bit passthrough:** `0` LSB error across the full signed 24-bit dynamic range (`-8,388,608 .. +8,388,607`).
- **Jitter-free hardware I²S clocking:** Runs `M052LBN` at `30.720 MHz` (`16 MHz` crystal PLL) so synchronized `PWMA` channels generate phase-locked `3.072 MHz` `MCLK` (`384 × Fs`) and `8.000 kHz` `LRCK` alongside `1.536 MHz` `SPI0` `BCK`. Long-term crystal drift between soundbar and subwoofer is absorbed by single-sample zero-crossing slips so `MCLK` and `LRCK` never modulate.
- **Pop-free RF error & dropout handling:** Audio payloads have no CRC on air; the decoder requires two agreeing RF copies per sample, validates `Packet A` headers against the `80,000`-tick (`5 ms`) / `+5 mod 8` TDMA grid, bridges isolated `<= 4`-sample gaps in 24-bit linear space, and applies a 32-sample (`4 ms`) linear fade and trajectory crossfade across multi-slot 2.4 GHz dropouts.

## Build and emulate

Requirements: `arm-none-eabi-gcc`, a host C compiler (`cc`/`clang`/`gcc`) for the cycle-accurate Cortex-M0 + `A7137` + `ES7144S` simulator (`sim/m052_sim.c`), and `python3`.

```sh
make test
```

To build for a different paired soundbar/subwoofer set, pass your 32-bit control sync ID, 32-bit audio sync ID, and 16-bit discriminator captured over SDR or SPI:

```sh
make CTRL_ID=0x91D37F56 AUDIO_ID=0x27DA7F56 DISC=0xABEF
```

You can also override IDs without recompiling by writing four 32-bit words to Data Flash at `0x0001FE00`: `0x57533935` (`"WS95"`), `ctrl_id`, `audio_id`, and `(disc << 16) | (~disc & 0xFFFF)`. Initial over-the-air pairing handshake with an unpaired soundbar is not implemented.

## Flash over SWD

Connect a CMSIS-DAP probe to `SWCLK` (`P4.6`, module castellation `30`), `SWDIO` (`P4.7`, castellation `31`), and `GND` (pin `17`), with the subwoofer board powered on (`3.3 V`). `nRST` is not required.

On a factory-locked `M052LBN`, pass `--unlock` once to run `numicro chip_erase` (clears `CONFIG0` to `0xFFFFFFFF`, unlocking SWD and setting `CBS = 11b` so the MCU always boots straight into `APROM` even if a UART adapter holds `RXD0` high):

```sh
./flash_swd.sh --unlock
```

Subsequent updates:

```sh
./flash_swd.sh
```

## UART console (`115200 8N1` on `P3.0` / `P3.1`)

The module's 4-pin debug header carries `UART0` at `115200 8N1` and prints link and 24-bit buffer telemetry every 5 seconds:

- `s` — print RF link, channel, hop, packet, and 24-bit I²S ring counters
- `r` — print clock frequencies, `P2 -> P1` boot pin continuity mask, detected `GIO2` pin, and 16-channel `A7137` calibration status
- `t` — toggle the internal 24-bit `62.5 Hz` (`-12 dBFS`) sine self-test tone
- `c` — cycle `ES7144S` Table-1 `MCLK` ratios at `30.720 MHz HCLK` (`3.072 MHz` `384×`, `5.120 MHz` `640×`, `1.024 MHz` `128×`)
- `h` — print key summary

## Hardware and protocol reference

| Block | `M052LBN` pins | Function |
|---|---|---|
| `A7137` `2 Mbps` FSK | `P0.4` `SCS`, `P0.5..0.7` `SPI1`, `P4.4` `GIO2` (auto-detected), `XTAL2` `16 MHz` → `XO` | 16 RF channels at `2404.5 + 5*k MHz` (`CHN = 9 + 10*k`); `5 ms` TDMA slots (`Packet A` header + 40 samples + 4-sample repeat; `Packet B` 40 samples rotated + 12-sample repeat) de-interleaved across an `8×8` matrix with row stride `[0, 6, 2, 4, 1, 7, 3, 5]`; 24-byte feedback reply `~300 µs` after each `80 ms` control advertisement; countdown channel hops at `5*N - 1.5 ms` |
| `ES7144S` 24-bit I²S | `P4.2/PWM2` `MCLK` (`3.072 MHz`), `P2.3/PWM3` → `P1.4` `LRCK` (`8.000 kHz`), `P1.7/SPICLK0` `BCK` (`1.536 MHz`), `P1.5/MOSI_0` `SD1` | `P2.3` (`Pin 22`) and `P1.4` (`Pin 47`) are tied on the module PCB so `PWM3` drives hardware `LRCK` while `P1.4` stays high-Z input; 32-bit `SPI0` frames shift 24-bit Philips I²S (`((uint32_t)s24 & 0xFFFFFF) << 7`) identically on Left and Right half-frames |
| Board I/O & SWD | `P1.2` `LED`, `P3.2` `KEY`, `P3.0/3.1` `UART0`, `P4.6/4.7` `SWD` | `LED` blinks `~2 Hz` while scanning and stays solid on while linked (`8.0 s` link-loss timeout); `SWD` remains enabled at runtime |
| Footprint | `8,140 / 8,192` B `APROM`, `2,216 / 4,096` B `SRAM` | `1,880` B free stack headroom above `.data` + `.bss` |

## Third-party headers

`cmsis/` contains ARM Cortex-M0 CMSIS core headers and Nuvoton `M051` peripheral register definitions under their original permissive licenses (`SPDX-License-Identifier: Apache-2.0` / BSD-3-Clause).
