"""Glasgow `cjtag-openocd` applet: transparent OpenOCD remote_bitbang bridge over 2-pin cJTAG OScan1."""

from __future__ import annotations

import asyncio

from glasgow.applet import GlasgowAppletV2
from glasgow.support import logging
from glasgow.support.endpoint import ServerEndpoint

from .gateware import (
    CJTAGComponent,
    CJTAGPorts,
    CMD_LED_OFF,
    CMD_LED_ON,
    CMD_RST_LOW,
    CMD_RST_RELEASE,
    CMD_WAIT_10US,
    CMD_WAIT_1MS,
)
from .protocol import build_oscan1_activation, cmd_oscan1

__all__ = ["CJTAGOpenOCDApplet", "RemoteBitbangOScan1Bridge"]


# 16-state IEEE 1149.1 JTAG TAP state machine for tracking TLR/reset transitions
TAP_RESET = 0
TAP_IDLE = 1
TAP_DRSELECT = 2
TAP_DRCAPTURE = 3
TAP_DRSHIFT = 4
TAP_DREXIT1 = 5
TAP_DRPAUSE = 6
TAP_DREXIT2 = 7
TAP_DRUPDATE = 8
TAP_IRSELECT = 9
TAP_IRCAPTURE = 10
TAP_IRSHIFT = 11
TAP_IREXIT1 = 12
TAP_IRPAUSE = 13
TAP_IREXIT2 = 14
TAP_IRUPDATE = 15

# (next_if_tms_0, next_if_tms_1)
TAP_NEXT = {
    TAP_RESET:     (TAP_IDLE,      TAP_RESET),
    TAP_IDLE:      (TAP_IDLE,      TAP_DRSELECT),
    TAP_DRSELECT:  (TAP_DRCAPTURE, TAP_IRSELECT),
    TAP_DRCAPTURE: (TAP_DRSHIFT,   TAP_DREXIT1),
    TAP_DRSHIFT:   (TAP_DRSHIFT,   TAP_DREXIT1),
    TAP_DREXIT1:   (TAP_DRPAUSE,   TAP_DRUPDATE),
    TAP_DRPAUSE:   (TAP_DRPAUSE,   TAP_DREXIT2),
    TAP_DREXIT2:   (TAP_DRSHIFT,   TAP_DRUPDATE),
    TAP_DRUPDATE:  (TAP_IDLE,      TAP_DRSELECT),
    TAP_IRSELECT:  (TAP_IRCAPTURE, TAP_RESET),
    TAP_IRCAPTURE: (TAP_IRSHIFT,   TAP_IREXIT1),
    TAP_IRSHIFT:   (TAP_IRSHIFT,   TAP_IREXIT1),
    TAP_IREXIT1:   (TAP_IRPAUSE,   TAP_IRUPDATE),
    TAP_IRPAUSE:   (TAP_IRPAUSE,   TAP_IREXIT2),
    TAP_IREXIT2:   (TAP_IRSHIFT,   TAP_IRUPDATE),
    TAP_IRUPDATE:  (TAP_IDLE,      TAP_DRSELECT),
}


class RemoteBitbangOScan1Bridge:
    """Translates OpenOCD `remote_bitbang` commands into FPGA OScan1 commands.

    Handles two TI CC26xx / IEEE 1149.7 OScan1 requirements transparently:
      1. **TLR / RESET_N re-activation:** Entering Test-Logic-Reset (5 consecutive
         clocks with TMS=1) or asserting RESET_N drops the CC26xx out of OScan1.
         The bridge tracks the JTAG TAP state and automatically re-runs the full
         OScan1 activation sequence on the first transition out of TLR (`TMS=0` ->
         Run-Test/Idle).
      2. **Zero-bit-shift TDO alignment (`clock-on-read`):** In 4-pin JTAG,
         OpenOCD's `bitbang_scan()` issues `write(tck=0, tms, tdi)` -> `R` ->
         `write(tck=1, tms, tdi)`, expecting `R` to sample the current shift bit's
         TDO before the rising TCK edge. In OScan1, that bit's TDO is returned on
         Cycle 2 of the same 3-clock packet that carries `(tms, tdi)`. Because
         OpenOCD has already set `(tms, tdi)` via `write(0, tms, tdi)` before `R`,
         the bridge executes the OScan1 3-clock packet on `R` (when `tck == 0`)
         and skips double-clocking on the immediately following `write(1, tms, tdi)`.
    """

    def __init__(
        self,
        logger: logging.Logger,
        pipe,
        *,
        oscan1_already_active: bool = False,
    ):
        self._logger = logger
        self._pipe = pipe

        self._tck = 0
        self._tms = 0
        self._tdi = 0
        self._srst = 0
        self._trst = 0

        if oscan1_already_active:
            self._tap_state = TAP_IDLE
            self._ones_streak = 0
            self._oscan1_active = True
            self._needs_reactivate = False
        else:
            self._tap_state = TAP_RESET
            self._ones_streak = 5
            self._oscan1_active = False
            self._needs_reactivate = True

        self._clocked_on_read = False
        self._last_tdo = 0

    def _queue_activation(self, out_cmds: bytearray, *, pulse_reset: bool = False) -> None:
        self._logger.debug("injecting OScan1 activation (pulse_reset=%s)", pulse_reset)
        out_cmds.extend(
            build_oscan1_activation(
                pulse_reset=pulse_reset,
                reset_ms=5,
                settle_ms=40,
            )
        )
        self._oscan1_active = True
        self._needs_reactivate = False
        self._tap_state = TAP_IDLE
        self._ones_streak = 0

    def _clock_one_bit(
        self,
        fpga_cmds: bytearray,
        tms: int,
        tdi: int,
        *,
        read_tdo: bool,
    ) -> bool:
        """Advance the JTAG TAP by one clock edge in OScan1.

        Returns True if an FPGA TDO byte will be produced for this clock.
        """
        if self._srst:
            self._tap_state = TAP_RESET
            self._oscan1_active = False
            self._needs_reactivate = True
            return False

        prev_state = self._tap_state
        if tms:
            self._ones_streak = min(self._ones_streak + 1, 8)
        else:
            self._ones_streak = 0

        if self._ones_streak >= 5:
            next_state = TAP_RESET
        else:
            next_state = TAP_NEXT[prev_state][tms]

        if next_state == TAP_RESET:
            # Entering or staying in Test-Logic-Reset drops CC26xx out of OScan1
            self._tap_state = TAP_RESET
            self._oscan1_active = False
            self._needs_reactivate = True
            return False

        if self._needs_reactivate:
            # Exiting TLR -> Run-Test/Idle: our activation sequence resets TAP to TLR,
            # locks CL2, switches to OScan1, exits CL2, and leaves TAP in Run-Test/Idle.
            self._queue_activation(fpga_cmds, pulse_reset=False)
            self._tap_state = TAP_IDLE
            return False

        fpga_cmds.append(cmd_oscan1(tms=tms, tdi=tdi, read_tdo=read_tdo))
        self._tap_state = next_state
        return read_tdo

    async def process_chunk(self, chunk: bytes) -> bytes:
        """Process a chunk of OpenOCD remote_bitbang bytes and return any read responses."""
        fpga_cmds = bytearray()
        fpga_tdo_count = 0
        # Each entry is either an index >= 0 into tdo_bytes or -1 (use _last_tdo)
        read_sources: list[int] = []

        for b in chunk:
            if ord("0") <= b <= ord("7"):
                val = b - ord("0")
                new_tdi = (val >> 0) & 1
                new_tms = (val >> 1) & 1
                new_tck = (val >> 2) & 1
                rising = (self._tck == 0 and new_tck == 1)
                self._tck = new_tck
                self._tms = new_tms
                self._tdi = new_tdi

                if new_tck == 0:
                    self._clocked_on_read = False
                    continue

                if not rising:
                    continue

                if self._clocked_on_read:
                    # Already clocked on the preceding `R` while tck==0
                    self._clocked_on_read = False
                    continue

                if self._clock_one_bit(fpga_cmds, new_tms, new_tdi, read_tdo=False):
                    fpga_tdo_count += 1

            elif b == ord("R"):
                if self._tck == 0 and not self._clocked_on_read:
                    # Execute the upcoming OScan1 bit now so its Cycle-2 TDO is returned for this `R`
                    produced = self._clock_one_bit(
                        fpga_cmds, self._tms, self._tdi, read_tdo=True
                    )
                    self._clocked_on_read = True
                    if produced:
                        read_sources.append(fpga_tdo_count)
                        fpga_tdo_count += 1
                    else:
                        read_sources.append(-1)
                else:
                    read_sources.append(fpga_tdo_count - 1 if fpga_tdo_count > 0 else -1)

            elif ord("r") <= b <= ord("u"):
                # remote_bitbang_reset(int trst, int srst): 'r'=00, 's'=01(srst), 't'=10(trst), 'u'=11
                bits = b - ord("r")
                new_srst = (bits >> 0) & 1
                new_trst = (bits >> 1) & 1

                if new_srst != self._srst:
                    if new_srst:
                        fpga_cmds.append(CMD_RST_LOW)
                    else:
                        fpga_cmds.append(CMD_RST_RELEASE)
                        # Let TI CC26xx boot ROM settle after RESET_N release
                        fpga_cmds.extend([CMD_WAIT_1MS] * 40)
                    self._oscan1_active = False
                    self._needs_reactivate = True
                    self._tap_state = TAP_RESET
                    self._ones_streak = 5
                    self._clocked_on_read = False
                    self._srst = new_srst

                if new_trst != self._trst:
                    self._trst = new_trst
                    if new_trst:
                        self._oscan1_active = False
                        self._needs_reactivate = True
                        self._tap_state = TAP_RESET
                        self._ones_streak = 5
                        self._clocked_on_read = False

            elif b == ord("B"):
                fpga_cmds.append(CMD_LED_ON)
            elif b == ord("b"):
                fpga_cmds.append(CMD_LED_OFF)
            elif b == ord("Z"):
                fpga_cmds.append(CMD_WAIT_1MS)
            elif b == ord("z"):
                fpga_cmds.append(CMD_WAIT_10US)
            elif b == ord("Q"):
                pass
            else:
                self._logger.warning("ignoring unknown remote_bitbang command 0x%02X", b)

        tdo_bytes = b""
        if fpga_cmds:
            await self._pipe.send(bytes(fpga_cmds))
            if fpga_tdo_count > 0:
                await self._pipe.flush()
                tdo_bytes = await self._pipe.recv(fpga_tdo_count)
            else:
                await self._pipe.flush()

        out_resp = bytearray()
        for src in read_sources:
            bit = self._last_tdo if src < 0 else (tdo_bytes[src] & 1)
            out_resp.append(ord("1") if bit else ord("0"))

        if fpga_tdo_count > 0:
            self._last_tdo = tdo_bytes[-1] & 1

        return bytes(out_resp)


class CJTAGOpenOCDApplet(GlasgowAppletV2):
    logger = logging.getLogger(__name__)
    help = "expose 2-pin cJTAG (OScan1) via OpenOCD remote bitbang interface"
    description = """
    Expose a TI 2-pin cJTAG (IEEE 1149.7 OScan1) target to OpenOCD via the
    `remote_bitbang` protocol over TCP or Unix socket.

    Automatically translates each 4-pin JTAG clock edge into a 3-clock OScan1
    transfer in the FPGA, aligns Cycle-2 TDO reads to OpenOCD's `R` commands,
    and transparently re-activates OScan1 whenever OpenOCD pulses RESET_N or
    enters Test-Logic-Reset (TLR).
    """
    required_revision = "C0"

    @classmethod
    def add_build_arguments(cls, parser, access):
        access.add_ports_arguments(parser, CJTAGPorts)
        parser.add_argument(
            "-f", "--frequency", metavar="FREQ", type=int, default=100,
            help="set TCKC frequency to FREQ kHz (default: %(default)s)")

    def build(self, args):
        with self.assembly.add_applet(self):
            ports = self.assembly.add_ports(CJTAGPorts, args)
            period_cyc = round(1 / (self.assembly.sys_clk_period * args.frequency * 1000))
            us_cyc = round(1 / (self.assembly.sys_clk_period * 1_000_000))
            component = self.assembly.add_submodule(
                CJTAGComponent(ports, period_cyc=period_cyc, us_cyc=us_cyc, pin_mux=False)
            )
            self._pipe = self.assembly.add_inout_pipe(
                component.o_stream, component.i_stream, in_flush=component.o_flush
            )

    @classmethod
    def add_run_arguments(cls, parser):
        ServerEndpoint.add_argument(parser, "endpoint")

    async def run(self, args):
        endpoint = await ServerEndpoint("socket", self.logger, args.endpoint)

        # Pulse RESET_N + activate OScan1 once at startup so the link is hot
        init_seq = build_oscan1_activation(pulse_reset=True, reset_ms=5, settle_ms=40)
        await self._pipe.send(init_seq)
        await self._pipe.flush()
        self.logger.info("initial OScan1 activation complete; waiting for OpenOCD")

        bridge = RemoteBitbangOScan1Bridge(
            self.logger, self._pipe, oscan1_already_active=True
        )

        while True:
            try:
                data = await endpoint.recv()
            except EOFError:
                self.logger.info("OpenOCD client disconnected")
                bridge = RemoteBitbangOScan1Bridge(
                    self.logger, self._pipe, oscan1_already_active=False
                )
                continue
            except asyncio.CancelledError:
                break
            if not data:
                # New connection notification from ServerEndpoint
                continue

            resp = await bridge.process_chunk(data)
            if resp:
                await endpoint.send(resp)
