#!/usr/bin/env python3
"""Read or replace the feedback table or arm one flagged reply over running SWD."""
import argparse
from pathlib import Path
import re
import struct
import subprocess
import tempfile

ELF = Path(__file__).resolve().parent / "build/ws9523dl_rx.elf"


def encode(table):
    if len(table) != 16:
        raise ValueError("expected 16 bytes, channel codes 00..0F")
    packet = bytearray(24)
    for code, value in enumerate(table):
        packet[(6 + code) ^ 3] = value
    return bytes(packet[4:])


def symbols(with_pulse=False):
    text = subprocess.check_output(["arm-none-eabi-nm", "-S", ELF], text=True)
    found = {}
    for line in text.splitlines():
        fields = line.split()
        if len(fields) == 4 and fields[2] in "bB":
            found[fields[3]] = (int(fields[0], 16), int(fields[1], 16))
    addrs = []
    fields = [("feedback_bank", 1), ("feedback_table", 80)]
    if with_pulse:
        fields.append(("feedback_pulse", 2))
    for name, size in fields:
        addr, actual = found[name]
        if actual != size or not 0x20000000 <= addr <= 0x20001000 - size:
            raise ValueError("unexpected mailbox layout")
        addrs.append(addr)
    if with_pulse and addrs[2] % 2:
        raise ValueError("unaligned pulse mailbox")
    return addrs


def pulse_word(rr, flag):
    if not 1 <= rr <= 15 or flag not in (0x00, 0x01, 0x10):
        raise ValueError("expected RR 01..0F and flag 00, 01 or 10")
    return (flag << 8) | (rr + 1)


def transact(serial, table=None, restore=False, *, pulse=None):
    if pulse is not None and (table is not None or restore):
        raise ValueError("a pulse cannot change the active table")
    word = pulse_word(*pulse) if pulse is not None else None
    bank, base, slot = symbols(with_pulse=True)
    with tempfile.TemporaryDirectory() as tmp:
        binary = Path(tmp) / "firmware.bin"
        subprocess.run(["arm-none-eabi-objcopy", "-O", "binary", ELF, binary], check=True)
        image = binary.read_bytes()
    if not 0 < len(image) <= 8192 or len(image) % 4:
        raise ValueError("unexpected image length")
    # Compare every programmed word against this ELF before using its symbols.
    expected = " ".join(hex(w) for w, in struct.iter_unpack("<I", image))
    script = f"""
    if {{[NuMicro.cpu curstate] ne "running"}} {{error "target is not running"}}
    if {{[read_memory 0x50000000 32 1] != 0x10005200}} {{error "wrong part"}}
    set actual [read_memory 0 32 {len(image)//4}]
    if {{[llength $actual] != {len(image)//4}}} {{error "short flash read"}}
    foreach x $actual y {{{expected}}} {{
        if {{$x != $y}} {{error "flash differs from local ELF"}}
    }}
    set old [read_memory {bank} 8 1]
    if {{$old > 2}} {{error "invalid bank"}}
    """
    if word is not None:
        # A single halfword commits both fields. The firmware clears it at
        # packet construction. A clear does not prove reception or even TX.
        script += f"""
        if {{[read_memory {slot} 16 1] != 0}} {{error "pulse already pending"}}
        write_memory {slot} 16 {{{word}}}
        for {{set i 0}} {{$i < 50}} {{incr i}} {{
            if {{[read_memory {slot} 16 1] == 0}} {{break}}
            sleep 10
        }}
        if {{[read_memory {slot} 16 1] != 0}} {{
            write_memory {slot} 16 {{0}}
            error "pulse timeout, cleared without retry"
        }}
        set next $old
        """
    elif restore:
        script += f"write_memory {slot} 16 {{0}}\n"
        script += f"set next 0\nwrite_memory {bank} 8 {{0}}\n"
    elif table is not None:
        data = " ".join(hex(w) for w in struct.unpack("<5I", encode(table)))
        script += f"""
        set next [expr {{$old == 1 ? 2 : 1}}]
        set dest [expr {{{base} + $next * 20}}]
        write_memory $dest 32 {{{data}}}
        set staged [read_memory $dest 32 5]
        if {{[llength $staged] != 5}} {{error "short SRAM read"}}
        foreach x $staged y {{{data}}} {{
            if {{$x != $y}} {{error "staging failed"}}
        }}
        if {{[read_memory {bank} 8 1] != $old}} {{error "selector changed"}}
        write_memory {bank} 8 [list $next]
        """
    else:
        script += "set next $old\n"
    script += f"""
    if {{[read_memory {bank} 8 1] != $next}} {{error "selector mismatch"}}
    echo "MAILBOX $next [read_memory {base} 8 60]"
    """
    cmd = ["openocd", "-f", "interface/cmsis-dap.cfg", "-c", "transport select swd",
           "-f", "target/numicro.cfg", "-c", "gdb_port disabled; telnet_port disabled; tcl_port disabled"]
    if serial:
        if not re.fullmatch(r"[a-zA-Z0-9_-]+", serial):
            raise ValueError("invalid serial")
        cmd += ["-c", "adapter serial " + serial]
    result = subprocess.run(cmd + ["-c", "init", "-c", script, "-c", "shutdown"],
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=12)
    match = re.search(r"^MAILBOX (.*)$", result.stdout, re.M)
    if result.returncode or not match:
        raise RuntimeError(result.stdout[-1200:])
    active, *values = [int(x, 0) for x in match[1].split()]
    if len(values) != 60 or active not in (0, 1, 2):
        raise RuntimeError("invalid mailbox readback")
    data = values[20*active:20*(active+1)]
    current = bytes(data[((6+i) ^ 3)-4] for i in range(16))
    if (restore and active) or (table is not None and current != table):
        raise RuntimeError("feedback readback mismatch")
    return active, current


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--serial", help="CMSIS-DAP serial")
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--table", type=bytes.fromhex, help="16 hex bytes in code order")
    group.add_argument("--restore", action="store_true", help="cancel any pending pulse and select live RSSI scan")
    group.add_argument("--pulse", nargs=2, metavar=("RR", "FLAG"), type=lambda s: int(s, 16),
                       help="one checked reply on RR 01..0F, flag 00 (control), 01 or 10 in hex")
    args = parser.parse_args()
    active, table = transact(args.serial, args.table, args.restore, pulse=args.pulse)
    print(f"bank={active} codes 00..0F = {table.hex(' ')}")


if __name__ == "__main__":
    main()
