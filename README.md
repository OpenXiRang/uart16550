# uart16550

NS16550A / QEMU `serial-mm` / Spike compatible UART IP (`RegIf` APB4 slave).

## Features

- Standard 16550A registers: `THR`/`RBR` (`0x00`), `IER` (`0x04`), `DLL`/`DLM` via `LCR.DLAB`, `IIR` (`0x08`), `LCR` (`0x0C`), `MCR` (`0x10` including internal loopback `MCR[4]`), `LSR` (`0x14`), `MSR` (`0x18`), `SCR` (`0x1C`), `FCR` (`0x24`).
- Configurable TX/RX FIFO depth (`fifoDepth`) and optional RS-485 DE transceiver mode (`mode: rs485`).
