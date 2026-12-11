"""Host-side IEEE 1149.7 2-pin cJTAG (OScan1) protocol driver for Glasgow.

Implements the TI CC13xx/CC26xx IEEE 1149.7 Control Level 2 activation sequence
per TI SWCU117 (Table 5-4) and IEEE Std 1149.7 (Check Packets):
  1. Optional RESET_N pulse + boot settle delay
  2. Test-Logic-Reset (25x TMSC=1) -> Run-Test/Idle (0)
  3. Enter & lock Control Level 2: ZBS(0), ZBS(0), Lock(1)
  4. STC1(1, 1)  : SREDGE = 1 (select rising-edge sampling) in JScan0
  5. STFMT(3, 9) : SCNFMT = OScan1 in JScan0, ending in Run-Test/Idle,
                   followed by a 4-clock all-zero Check Packet
  6. CCE(7, 0)   : Conditional Command Enable in OScan1,
                   followed by a 7-clock all-zero Check Packet
  7. STMC(0, 1)  : Exit Command Level in OScan1,
                   followed by a 7-clock all-zero Check Packet
"""

from __future__ import annotations

import logging
from collections.abc import Iterable

from .gateware import (
    CMD_ESCAPE_BASE,
    CMD_LED_OFF,
    CMD_LED_ON,
    CMD_OSCAN1_BASE,
    CMD_PERM_BASE,
    CMD_PING,
    CMD_RAW_BASE,
    CMD_RELEASE_BUS,
    CMD_RST_HIGH,
    CMD_RST_LOW,
    CMD_RST_RELEASE,
    CMD_WAIT_10US,
    CMD_WAIT_1MS,
)

# TI JEDEC manufacturer ID (bank 0, id 0x17 -> bits [11:1] = 0x017, bit 0 = 1 -> low 12 bits 0x02F)
TI_JEDEC_MFG_ID = 0x017

# ICEPick-C 6-bit IR opcodes (TI SWCU117 Ch. 5)
ICEPICK_IR_LEN = 6
ICEPICK_IR_BYPASS = 0x00
ICEPICK_IR_ROUTER = 0x02
ICEPICK_IR_IDCODE = 0x04
ICEPICK_IR_CONNECT = 0x07

# IEEE 1149.7 Control Level 2 TAP.7 command opcodes (TI SWCU117 Table 5-4)
TAP7_STMC = 0   # Store Miscellaneous (param 1 = Exit Command Level)
TAP7_STC1 = 1   # Store Control Characteristics 1 (param 1 = SREDGE=1)
TAP7_STC2 = 2   # Store Control Characteristics 2
TAP7_STFMT = 3  # Store Scan Format (param 9 = OScan1)
TAP7_CCE = 7    # Conditional Command Enable (param 0)

SCNFMT_OSCAN1 = 9


def cmd_oscan1(tms: int, tdi: int = 1, read_tdo: bool = False) -> int:
    return CMD_OSCAN1_BASE | (tdi & 1) | ((tms & 1) << 1) | ((1 if read_tdo else 0) << 2)


def cmd_raw(tmsc_o: int, tmsc_oe: int = 1, read_tmsc: bool = False) -> int:
    return CMD_RAW_BASE | (tmsc_o & 1) | ((tmsc_oe & 1) << 1) | ((1 if read_tmsc else 0) << 2)


def cmd_escape(edges: int) -> int:
    if not (1 <= edges <= 15):
        raise ValueError(f"escape edge count must be 1..15, got {edges}")
    return CMD_ESCAPE_BASE | (edges & 0x0F)


def build_raw_tms(tms_bits: Iterable[int]) -> bytes:
    return bytes(cmd_raw(b, tmsc_oe=1, read_tmsc=False) for b in tms_bits)


def _dr_scan_tms_bits(shift_clocks: int, *, via_pause: bool = True) -> list[int]:
    if not (0 <= shift_clocks <= 31):
        raise ValueError(f"TAP.7 Control Level 2 value must be 0..31, got {shift_clocks}")
    if shift_clocks == 0:
        # Zero-Bit DR Scan (ZBS) / command part value 0
        if via_pause:
            return [1, 0, 1, 0, 1, 1, 0]
        return [1, 0, 1, 1, 0]
    if via_pause:
        return [1, 0, 1, 0, 1, 0] + [0] * (shift_clocks - 1) + [1, 1, 0]
    return [1, 0, 0] + [0] * (shift_clocks - 1) + [1, 1, 0]


def build_raw_dr_scan(shift_clocks: int, *, via_pause: bool = True) -> bytes:
    """Build raw JScan0 TMS sequence for a DR scan with `shift_clocks` Shift-DR cycles.

    Assumes start in Run-Test/Idle and returns to Run-Test/Idle.
    """
    return build_raw_tms(_dr_scan_tms_bits(shift_clocks, via_pause=via_pause))


def build_tap7_cmd(cp0: int, cp1: int, *, via_pause: bool = True) -> bytes:
    """Build a 2-part IEEE 1149.7 Control Level 2 TAP.7 command (CP0, CP1) in JScan0."""
    return build_raw_dr_scan(cp0, via_pause=via_pause) + build_raw_dr_scan(cp1, via_pause=via_pause)


def build_oscan1_tms(tms_bits: Iterable[int], tdi: int = 1) -> bytes:
    return bytes(cmd_oscan1(tms=b, tdi=tdi, read_tdo=False) for b in tms_bits)


def build_oscan1_dr_scan(shift_clocks: int, *, via_pause: bool = True) -> bytes:
    """Build OScan1 TMS sequence for a DR scan with `shift_clocks` Shift-DR cycles."""
    return build_oscan1_tms(_dr_scan_tms_bits(shift_clocks, via_pause=via_pause), tdi=1)


def build_oscan1_tap7_cmd(cp0: int, cp1: int, *, check_clocks: int = 7, via_pause: bool = True) -> bytes:
    """Build a 2-part TAP.7 command in OScan1 followed by a host-driven Check Packet."""
    return (
        build_oscan1_dr_scan(cp0, via_pause=via_pause)
        + build_oscan1_dr_scan(cp1, via_pause=via_pause)
        + build_raw_tms([0] * check_clocks)
    )


def build_oscan1_activation(
    *,
    pulse_reset: bool = False,
    reset_ms: int = 5,
    settle_ms: int = 40,
    check_clocks: int = 7,
) -> bytes:
    """Build the FPGA command sequence to activate IEEE 1149.7 OScan1 on TI CC13xx/CC26xx.

    Leaves the target in Run-Test/Idle in active 2-pin OScan1 mode with Control Level 2
    cleanly exited and the ICEPick-C TAP ready for standard JTAG IR/DR scans.
    """
    buf = bytearray()

    if pulse_reset:
        buf.append(CMD_RST_LOW)
        buf.extend([CMD_WAIT_1MS] * reset_ms)
        buf.append(CMD_RST_RELEASE)
        buf.extend([CMD_WAIT_1MS] * settle_ms)

    # 1. IEEE 1149.7 Reset Escape (>=8 TMSC edges while TCKC=1) cleanly returns the
    #    target to base JScan0 even if already in OScan1, then force TLR -> Run-Test/Idle.
    buf.append(cmd_escape(10))
    buf.extend(build_raw_tms([1] * 25 + [0]))

    # 2. Enter & lock Control Level 2: two 0-bit DR scans + one 1-bit DR scan
    buf.extend(build_raw_dr_scan(0, via_pause=True))
    buf.extend(build_raw_dr_scan(0, via_pause=True))
    buf.extend(build_raw_dr_scan(1, via_pause=True))

    # 3. STC1(1, 1): SREDGE = 1 (select rising-edge sampling)
    buf.extend(build_tap7_cmd(TAP7_STC1, 1, via_pause=True))

    # 4. STFMT(3, 9): switch to OScan1, ending in Run-Test/Idle, then 4-clock all-zero Check Packet
    buf.extend(build_tap7_cmd(TAP7_STFMT, SCNFMT_OSCAN1, via_pause=True))
    buf.extend(build_raw_tms([0] * 4))

    # 5. Now in OScan1: CCE(7, 0) (Conditional Command Enable) + Check Packet (7 raw TMSC=0 clocks)
    buf.extend(build_oscan1_tap7_cmd(TAP7_CCE, 0, check_clocks=check_clocks, via_pause=True))

    # 6. STMC(0, 1) (Exit Command Level) + Check Packet (7 raw TMSC=0 clocks)
    buf.extend(build_oscan1_tap7_cmd(TAP7_STMC, 1, check_clocks=check_clocks, via_pause=True))

    return bytes(buf)


def decode_idcode(idcode: int) -> dict[str, int | bool]:
    """Decode a 32-bit IEEE 1149.1 IDCODE."""
    return {
        "raw": idcode,
        "present": bool(idcode & 1),
        "manufacturer": (idcode >> 1) & 0x7FF,
        "part": (idcode >> 12) & 0xFFFF,
        "version": (idcode >> 28) & 0xF,
    }


def is_valid_ti_idcode(idcode: int) -> bool:
    if idcode in (0x00000000, 0xFFFFFFFF):
        return False
    info = decode_idcode(idcode)
    return bool(info["present"]) and info["manufacturer"] == TI_JEDEC_MFG_ID


class CJTAGInterface:
    """Async host interface to CJTAGComponent over a Glasgow pipe."""

    def __init__(self, logger: logging.Logger, pipe):
        self._logger = logger
        self._pipe = pipe

    async def ping(self) -> None:
        await self._pipe.send(bytes([CMD_PING]))
        await self._pipe.flush()
        resp = await self._pipe.recv(1)
        if resp != bytes([CMD_PING]):
            raise RuntimeError(f"unexpected ping response: {resp!r}")

    async def set_permutation(self, perm_index: int) -> None:
        if not (0 <= perm_index < 6):
            raise ValueError(f"perm_index must be 0..5, got {perm_index}")
        await self._pipe.send(bytes([CMD_PERM_BASE + perm_index]))

    async def release_bus(self) -> None:
        await self._pipe.send(bytes([CMD_RELEASE_BUS]))
        await self._pipe.flush()

    async def set_reset(self, asserted: bool) -> None:
        await self._pipe.send(bytes([CMD_RST_LOW if asserted else CMD_RST_RELEASE]))
        await self._pipe.flush()

    async def wait_ms(self, ms: int) -> None:
        if ms > 0:
            await self._pipe.send(bytes([CMD_WAIT_1MS] * ms))

    async def set_led(self, on: bool) -> None:
        await self._pipe.send(bytes([CMD_LED_ON if on else CMD_LED_OFF]))

    async def send_raw(self, data: bytes) -> None:
        if data:
            await self._pipe.send(data)

    async def activate_oscan1(
        self,
        *,
        pulse_reset: bool = False,
        reset_ms: int = 5,
        settle_ms: int = 40,
        check_clocks: int = 7,
    ) -> None:
        seq = build_oscan1_activation(
            pulse_reset=pulse_reset,
            reset_ms=reset_ms,
            settle_ms=settle_ms,
            check_clocks=check_clocks,
        )
        await self._pipe.send(seq)
        await self._pipe.flush()

    async def oscan1_scan_bits(
        self,
        *,
        is_ir: bool,
        length: int,
        tdi_value: int,
        end_idle: bool = True,
    ) -> int:
        """Perform an IR or DR scan from Run-Test/Idle in OScan1 mode.

        Returns the `length`-bit LSB-first integer shifted out on TDO during Shift-IR/DR.
        """
        cmds = bytearray()
        if is_ir:
            # IDLE -> DRSELECT(1) -> IRSELECT(1) -> IRCAPTURE(0) -> IRSHIFT(0)
            cmds.append(cmd_oscan1(tms=1, tdi=1, read_tdo=False))
            cmds.append(cmd_oscan1(tms=1, tdi=1, read_tdo=False))
            cmds.append(cmd_oscan1(tms=0, tdi=1, read_tdo=False))
            cmds.append(cmd_oscan1(tms=0, tdi=1, read_tdo=False))
        else:
            # IDLE -> DRSELECT(1) -> DRCAPTURE(0) -> DRSHIFT(0)
            cmds.append(cmd_oscan1(tms=1, tdi=1, read_tdo=False))
            cmds.append(cmd_oscan1(tms=0, tdi=1, read_tdo=False))
            cmds.append(cmd_oscan1(tms=0, tdi=1, read_tdo=False))

        for i in range(length):
            bit_tdi = (tdi_value >> i) & 1
            bit_tms = 1 if (i == length - 1) else 0
            cmds.append(cmd_oscan1(tms=bit_tms, tdi=bit_tdi, read_tdo=True))

        # EXIT1 -> UPDATE(1) -> IDLE(0)
        cmds.append(cmd_oscan1(tms=1, tdi=1, read_tdo=False))
        if end_idle:
            cmds.append(cmd_oscan1(tms=0, tdi=1, read_tdo=False))

        await self._pipe.send(bytes(cmds))
        await self._pipe.flush()

        samples = await self._pipe.recv(length)
        val = 0
        for i, sample in enumerate(samples):
            if sample & 1:
                val |= 1 << i
        return val

    async def read_icepick_idcode(self, *, load_ir: bool = True) -> dict[str, int]:
        """Read the 32-bit ICEPick-C IDCODE in OScan1 mode."""
        ir_capture = 0
        if load_ir:
            ir_capture = await self.oscan1_scan_bits(
                is_ir=True, length=ICEPICK_IR_LEN, tdi_value=ICEPICK_IR_IDCODE
            )
        idcode = await self.oscan1_scan_bits(
            is_ir=False, length=32, tdi_value=0
        )
        return {
            "ir_capture": ir_capture,
            "idcode": idcode,
        }
