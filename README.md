# glasgow-cjtag

Out-of-tree **Glasgow Interface Explorer** V2 applets (`cjtag-probe` and `cjtag-openocd`) implementing **IEEE 1149.7 2-pin cJTAG (`OScan1`)** in Amaranth HDL for Texas Instruments **CC13xx / CC26xx** wireless MCUs (hardware-verified on **TI CC2640R2F** with OpenOCD `0.12.0`).

## Features

- **Hardware-timed Amaranth HDL OScan1 engine (`glasgow_cjtag/gateware.py`):**
  - 3-clock OScan1 bit transfers (`Cycle 0 = ~TDI`, `Cycle 1 = TMS`, `Cycle 2 = tri-state turnaround + mid-HIGH TDO sample`) with explicit post-`TCKC`-fall hold time before updating `TMSC`.
  - Raw 1-clock JScan0 transfers, IEEE 1149.7 Escape sequences (1–15 `TMSC` edges while `TCKC=1`), open-drain `RESET_N` control, and an optional 6-permutation 3-pin mux for automatic pinout detection.
- **TI CC13xx/CC26xx IEEE 1149.7 activation (`glasgow_cjtag/protocol.py`):**
  - Implements the Control Level 2 activation sequence per TI `SWCU117` (Table 5-4) and IEEE Std 1149.7 Check Packets:
    1. Optional `RESET_N` pulse + boot settle delay
    2. Reset Escape (`10` edges) → `TLR` (`25× TMSC=1`) → `Run-Test/Idle`
    3. Lock Control Level 2 (`ZBS(0)`, `ZBS(0)`, `Lock(1)`)
    4. `STC1(1, 1)` (`SREDGE=1`) in JScan0
    5. `STFMT(3, 9)` (`OScan1`) in JScan0 + **4-clock** all-zero Check Packet
    6. `CCE(7, 0)` (Conditional Command Enable) in OScan1 + **7-clock** all-zero Check Packet
    7. `STMC(0, 1)` (Exit Command Level) in OScan1 + **7-clock** all-zero Check Packet
- **Pinout auto-detection & IDCODE probe (`cjtag-probe`):**
  - Tests all 6 permutations of 3 pins (`--detect --pins A0,A1,A6`) to identify `TCKC`, `TMSC`, and `RESET_N`, returning the decoded ICEPick-C `IDCODE` and `Capture-IR`.
- **Transparent OpenOCD `remote_bitbang` bridge (`cjtag-openocd`):**
  - Translates OpenOCD 4-pin JTAG `remote_bitbang` streams into 2-pin OScan1 on the FPGA.
  - Uses **clock-on-read** alignment so OpenOCD's `write(0, tms, tdi) -> R -> write(1, tms, tdi)` pattern reads Cycle-2 `TDO` with zero bit shift.
  - Tracks the 16-state JTAG TAP FSM and automatically re-activates OScan1 whenever OpenOCD enters Test-Logic-Reset (`5× TMS=1`) or toggles `RESET_N`.

## Hardware Notes (Glasgow Rev C3 + TI CC2640R2F)

- **Target voltage:** CC26xx `VDDS` is rated `1.8–3.8 V` (remove any coin cell if powering from Glasgow `VIOA`, e.g. `-V 3.0` with the applet's `250 mA` current limit).
- **Pull-up configuration:** `TMSC` defaults to `PullState.Float` on Glasgow so the CC26xx's internal pull-up / bus-keeper handles Cycle-2 turnaround cleanly without contention against Glasgow Rev C3's pull-up network.
- **Clock speed:** Starts conservatively at `100 kHz` (`-f 100`), which yields ~3 KB/s flash readback over OpenOCD `remote_bitbang`.

## Quickstart

This repository includes pre-populated PEP 376 `.dist-info` metadata so you can run the applets directly from a checkout via `PYTHONPATH=.` without modifying Glasgow's Python environment (or install it with `pip install -e .` into your Glasgow environment).

### 1. Auto-Detect Pinout & Read ICEPick-C `IDCODE`

```bash
PYTHONPATH=. \
GLASGOW_OUT_OF_TREE_APPLETS=I-am-okay-with-breaking-changes \
glasgow run cjtag-probe -V 3.0 --detect --pins A0,A1,A6 -f 100 detect
```

Or probe known pins directly:

```bash
PYTHONPATH=. \
GLASGOW_OUT_OF_TREE_APPLETS=I-am-okay-with-breaking-changes \
glasgow run cjtag-probe -V 3.0 --tckc A1 --tmsc A0 --rst A6 -f 100 idcode
```

### 2. Bridge to OpenOCD (`cjtag-openocd`)

Terminal 1 (Glasgow FPGA bridge):

```bash
PYTHONPATH=. \
GLASGOW_OUT_OF_TREE_APPLETS=I-am-okay-with-breaking-changes \
glasgow run cjtag-openocd -V 3.0 --tckc A1 --tmsc A0 --rst A6 -f 100 tcp:127.0.0.1:2222
```

Terminal 2 (OpenOCD — read-only inspect & 128 KB flash dump example):

```bash
openocd -f configs/cc2640r2f_cjtag.cfg \
  -c "init; halt; dump_image cc2640r2f_flash.bin 0x00000000 0x20000; shutdown"
```

### 3. Run Amaranth Simulation & Bridge Unit Tests

Run with the Python interpreter from your Glasgow environment (which has `amaranth` and `glasgow` installed):

```bash
PYTHONPATH=. python -m unittest discover -s tests -v
```

## Hardware Verification Summary

Verified on a TI `CC2640R2F` (VQFN-32 `RHB`) via Glasgow Rev C3 (`VIOA = 3.0 V`, `TCKC = 100 kHz`):
- `cjtag-probe --detect`: uniquely identified `--tckc A1 --tmsc A0 --rst A6`, reading `IDCODE = 0xBB99A02F` (TI JEDEC `0x017`, part `0xB99A`, version `0xB`) and `Capture-IR = 0x01`.
- `cjtag-openocd` + OpenOCD `0.12.0`: detected ICEPick-C (`0xBB99A02F`), routed Cortex-M3 r2p1 DAP, halted target, read `FCFG1`/`CCFG`, and performed two independent 128 KB flash dumps (`0x00000000`–`0x0001FFFF`) verified bit-for-bit identical via SHA-256.

## References

- TI CC13xx/CC26xx SimpleLink Wireless MCU Technical Reference Manual (`SWCU117`), Chapter 5 (*JTAG Interface*, Table 5-4)
- IEEE Std 1149.7 (cJTAG / Reduced-Pin and Enhanced-Functionality TAP)
- OpenOCD Gerrit `10276` (*tcl/target/ti: bring up CC13x0/CC26x0 over two pin cJTAG*) and `10172`

## License

[MIT](LICENSE)
