"""Glasgow `cjtag-probe` applet: OScan1 pinout auto-detection & ICEPick-C IDCODE probe."""

from __future__ import annotations

import argparse

from glasgow.applet import GlasgowAppletV2
from glasgow.support import logging

from .gateware import CJTAGComponent, CJTAGDetectPorts, CJTAGPorts, PERMUTATIONS
from .protocol import (
    CJTAGInterface,
    decode_idcode,
    is_valid_ti_idcode,
)

__all__ = ["CJTAGProbeApplet"]


class CJTAGProbeApplet(GlasgowAppletV2):
    logger = logging.getLogger(__name__)
    help = "probe TI CC26xx targets via 2-pin cJTAG (IEEE 1149.7 OScan1)"
    description = """
    Probe Texas Instruments 2-pin cJTAG (IEEE 1149.7 OScan1) targets such as CC2640R2F.

    Use `--detect detect` to scan all 6 permutations of 3 pins (default: A0,A1,A6)
    to identify TCKC, TMSC, and RESET_N and read the 32-bit ICEPick-C IDCODE.

    Use `idcode` with explicit `--tckc`, `--tmsc`, `--rst` pins to verify OScan1
    activation and decode the ICEPick-C IDCODE.
    """
    required_revision = "C0"

    @classmethod
    def add_build_arguments(cls, parser, access):
        parser.add_argument(
            "--detect", action="store_true", default=False,
            help="build with 3-pin permutation mux for `detect` subcommand (uses --pins)")
        access.add_ports_arguments(parser, CJTAGPorts)
        parser.add_argument(
            "--pins", metavar="PINS", type=str, default="A0,A1,A6",
            help="3 pins for --detect mode, comma-separated (default: %(default)s)")
        parser.add_argument(
            "-f", "--frequency", metavar="FREQ", type=int, default=100,
            help="set TCKC frequency to FREQ kHz (default: %(default)s)")

    def build(self, args):
        with self.assembly.add_applet(self):
            period_cyc = round(1 / (self.assembly.sys_clk_period * args.frequency * 1000))
            us_cyc = round(1 / (self.assembly.sys_clk_period * 1_000_000))

            if args.detect:
                from glasgow.abstract import GlasgowPin
                detect_args = argparse.Namespace(
                    supply=args.supply,
                    pins=GlasgowPin.parse(args.pins),
                )
                ports = self.assembly.add_ports(CJTAGDetectPorts, detect_args)
                self._detect_pin_names = [str(p) for p in detect_args.pins]
                component = self.assembly.add_submodule(
                    CJTAGComponent(ports, period_cyc=period_cyc, us_cyc=us_cyc, pin_mux=True)
                )
            else:
                ports = self.assembly.add_ports(CJTAGPorts, args)
                self._detect_pin_names = None
                component = self.assembly.add_submodule(
                    CJTAGComponent(ports, period_cyc=period_cyc, us_cyc=us_cyc, pin_mux=False)
                )

            pipe = self.assembly.add_inout_pipe(
                component.o_stream, component.i_stream, in_flush=component.o_flush
            )
            self.cjtag_iface = CJTAGInterface(self.logger, pipe)

    @classmethod
    def add_run_arguments(cls, parser):
        p_op = parser.add_subparsers(dest="operation", metavar="OPERATION", required=True)

        p_detect = p_op.add_parser(
            "detect", help="try all 6 (TCKC, TMSC, RESET_N) pin permutations and read IDCODE"
        )
        p_detect.add_argument(
            "--no-reset", action="store_true", default=False,
            help="skip pulsing RESET_N before activation")

        p_id = p_op.add_parser(
            "idcode", help="activate OScan1 on configured pins and read ICEPick-C IDCODE"
        )
        p_id.add_argument(
            "--no-reset", action="store_true", default=False,
            help="skip pulsing RESET_N before activation")

    async def _probe_once(self, *, pulse_reset: bool) -> dict[str, int]:
        await self.cjtag_iface.activate_oscan1(
            pulse_reset=pulse_reset, reset_ms=5, settle_ms=40
        )
        # First read DR directly (after TLR, ICEPick-C IR defaults to IDCODE),
        # then explicitly load IR=0x04 (capturing 0x01) and re-read DR.
        res_direct = await self.cjtag_iface.read_icepick_idcode(load_ir=False)
        res_ir = await self.cjtag_iface.read_icepick_idcode(load_ir=True)
        return {
            "direct_idcode": res_direct["idcode"],
            "ir_capture": res_ir["ir_capture"],
            "ir_idcode": res_ir["idcode"],
        }

    def _format_idcode(self, idcode: int) -> str:
        info = decode_idcode(idcode)
        return (
            f"0x{idcode:08X} "
            f"(version=0x{info['version']:X}, part=0x{info['part']:04X}, "
            f"mfg=0x{info['manufacturer']:03X}, present={int(info['present'])})"
        )

    async def run(self, args):
        await self.cjtag_iface.ping()
        self.logger.info("FPGA cJTAG engine responding")

        if args.operation == "detect":
            if self._detect_pin_names is None:
                raise RuntimeError("pass --detect before the `detect` subcommand")

            pulse_reset = not args.no_reset
            winners = []

            for p_idx, (i_tckc, i_tmsc, i_rst) in enumerate(PERMUTATIONS):
                tckc_name = self._detect_pin_names[i_tckc]
                tmsc_name = self._detect_pin_names[i_tmsc]
                rst_name = self._detect_pin_names[i_rst]
                await self.cjtag_iface.set_permutation(p_idx)

                res = await self._probe_once(pulse_reset=pulse_reset)
                self.logger.info(
                    "perm %d (--tckc %s --tmsc %s --rst %s): "
                    "direct=0x%08X  ir_cap=0x%02X  ir_dr=0x%08X",
                    p_idx, tckc_name, tmsc_name, rst_name,
                    res["direct_idcode"], res["ir_capture"], res["ir_idcode"],
                )

                if is_valid_ti_idcode(res["direct_idcode"]) or is_valid_ti_idcode(res["ir_idcode"]):
                    val = res["ir_idcode"] if is_valid_ti_idcode(res["ir_idcode"]) else res["direct_idcode"]
                    winners.append((tckc_name, tmsc_name, rst_name, res["ir_capture"], val))

                await self.cjtag_iface.release_bus()

            if winners:
                self.logger.info("=== DETECTED cJTAG PINOUT ===")
                for tckc_name, tmsc_name, rst_name, ir_cap, val in winners:
                    self.logger.info(
                        "  --tckc %s --tmsc %s --rst %s  |  IR_cap=0x%02X  |  IDCODE=%s",
                        tckc_name, tmsc_name, rst_name, ir_cap, self._format_idcode(val),
                    )
            else:
                self.logger.warning("no valid TI ICEPick-C IDCODE detected on any permutation")

        elif args.operation == "idcode":
            res = await self._probe_once(pulse_reset=not args.no_reset)
            self.logger.info(
                "direct=0x%08X  ir_cap=0x%02X  ir_dr=0x%08X",
                res["direct_idcode"], res["ir_capture"], res["ir_idcode"],
            )
            if is_valid_ti_idcode(res["ir_idcode"]):
                self.logger.info("ICEPick-C IDCODE: %s", self._format_idcode(res["ir_idcode"]))
            elif is_valid_ti_idcode(res["direct_idcode"]):
                self.logger.info("ICEPick-C IDCODE (direct): %s", self._format_idcode(res["direct_idcode"]))
            else:
                self.logger.warning("did not read a valid TI ICEPick-C IDCODE")
            await self.cjtag_iface.release_bus()
