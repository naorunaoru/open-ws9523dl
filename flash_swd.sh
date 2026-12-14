#!/usr/bin/env bash
# Flash and verify ws9523dl_rx.elf onto Nuvoton M052LBN over CMSIS-DAP SWD.
# Pass `--unlock` if flashing a factory-locked chip for the first time (`numicro chip_erase`).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ELF="${SCRIPT_DIR}/build/ws9523dl_rx.elf"

if [[ ! -f "${ELF}" ]]; then
  echo "Building firmware first..."
  make -C "${SCRIPT_DIR}"
fi

if [[ "${1:-}" == "--unlock" ]]; then
  openocd \
    -f interface/cmsis-dap.cfg \
    -c "transport select swd" \
    -f target/numicro.cfg \
    -c "init; halt; numicro chip_erase; shutdown" || true
fi

openocd \
  -f interface/cmsis-dap.cfg \
  -c "transport select swd" \
  -f target/numicro.cfg \
  -c "init" \
  -c "reset halt" \
  -c "program ${ELF} verify" \
  -c "reset run" \
  -c "shutdown"
