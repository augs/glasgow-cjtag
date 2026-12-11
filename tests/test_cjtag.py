"""Simulation & unit tests for glasgow_cjtag gateware and OpenOCD bridge."""

import asyncio
import logging
import unittest

from amaranth.sim import Simulator

from glasgow_cjtag.gateware import (
    CJTAGComponent,
    CMD_PING,
)
from glasgow_cjtag.openocd import RemoteBitbangOScan1Bridge, TAP_IDLE, TAP_DRSHIFT
from glasgow_cjtag.protocol import (
    build_oscan1_activation,
    cmd_escape,
    cmd_oscan1,
    decode_idcode,
    is_valid_ti_idcode,
)


class FakePipe:
    def __init__(self):
        self.sent = bytearray()
        self.recv_queue = bytearray()

    async def send(self, data):
        self.sent.extend(data)

    async def flush(self):
        pass

    async def recv(self, length):
        assert len(self.recv_queue) >= length, f"needed {length}, have {len(self.recv_queue)}"
        out = bytes(self.recv_queue[:length])
        del self.recv_queue[:length]
        return out


class TestCJTAGGateware(unittest.TestCase):
    def test_oscan1_waveform_hold_and_tdo_sample(self):
        """Verify 3-cycle OScan1 timing: Cycle 0=~TDI, Cycle 1=TMS, Cycle 2=tri-state+sample TDO,
        and verify TMSC never changes on the exact cycle TCKC falls."""
        from amaranth.lib import io

        class DummyPorts:
            tckc = io.SimulationPort("io", 1, name="tckc")
            tmsc = io.SimulationPort("io", 1, name="tmsc")
            rst  = io.SimulationPort("io", 1, name="rst")

        ports = DummyPorts()
        dut = CJTAGComponent(ports, period_cyc=8, us_cyc=1, pin_mux=False)

        captured_edges = []

        async def testbench(ctx):
            # Send ping first
            ctx.set(dut.i_stream.payload, CMD_PING)
            ctx.set(dut.i_stream.valid, 1)
            while not ctx.get(dut.i_stream.ready):
                await ctx.tick()
            await ctx.tick()
            ctx.set(dut.i_stream.valid, 0)

            ctx.set(dut.o_stream.ready, 1)
            while not ctx.get(dut.o_stream.valid):
                await ctx.tick()
            assert ctx.get(dut.o_stream.payload) == CMD_PING
            await ctx.tick()

            # Send OScan1 bit: tdi=1 (-> ~tdi=0), tms=1, read_tdo=1
            ctx.set(dut.i_stream.payload, cmd_oscan1(tms=1, tdi=1, read_tdo=True))
            ctx.set(dut.i_stream.valid, 1)
            while not ctx.get(dut.i_stream.ready):
                await ctx.tick()
            await ctx.tick()
            ctx.set(dut.i_stream.valid, 0)

            prev_tckc = 0
            prev_tmsc_o = ctx.get(ports.tmsc.o)
            prev_tmsc_oe = ctx.get(ports.tmsc.oe)
            resp = None
            for _ in range(100):
                tckc = ctx.get(ports.tckc.o)
                tmsc_oe = ctx.get(ports.tmsc.oe)
                tmsc_o = ctx.get(ports.tmsc.o)
                if tmsc_oe == 0:
                    ctx.set(ports.tmsc.i, 1)
                else:
                    ctx.set(ports.tmsc.i, tmsc_o)

                # Verify TMSC does not change on the exact cycle TCKC falls
                if prev_tckc == 1 and tckc == 0:
                    assert tmsc_oe == prev_tmsc_oe and tmsc_o == prev_tmsc_o, (
                        "TMSC changed on exact TCKC falling edge"
                    )

                if prev_tckc == 0 and tckc == 1:
                    captured_edges.append((tmsc_oe, tmsc_o))
                prev_tckc = tckc
                prev_tmsc_o = tmsc_o
                prev_tmsc_oe = tmsc_oe

                if ctx.get(dut.o_stream.valid):
                    resp = ctx.get(dut.o_stream.payload)
                    break
                await ctx.tick()

            assert len(captured_edges) == 3, f"expected 3 TCKC rising edges, got {captured_edges}"
            assert captured_edges[0] == (1, 0), f"Cycle 0 should drive ~tdi=0, got {captured_edges[0]}"
            assert captured_edges[1] == (1, 1), f"Cycle 1 should drive tms=1, got {captured_edges[1]}"
            assert captured_edges[2][0] == 0, f"Cycle 2 should tri-state TMSC, got {captured_edges[2]}"
            assert resp == 1, f"expected sampled TDO=1, got {resp}"

            # Now test tdi=0 (-> ~tdi=1), tms=0, target TDO=0
            captured_edges.clear()
            await ctx.tick()
            ctx.set(dut.i_stream.payload, cmd_oscan1(tms=0, tdi=0, read_tdo=True))
            ctx.set(dut.i_stream.valid, 1)
            while not ctx.get(dut.i_stream.ready):
                await ctx.tick()
            await ctx.tick()
            ctx.set(dut.i_stream.valid, 0)

            prev_tckc = 0
            resp = None
            for _ in range(100):
                tckc = ctx.get(ports.tckc.o)
                tmsc_oe = ctx.get(ports.tmsc.oe)
                tmsc_o = ctx.get(ports.tmsc.o)
                if tmsc_oe == 0:
                    ctx.set(ports.tmsc.i, 0)
                else:
                    ctx.set(ports.tmsc.i, tmsc_o)
                if prev_tckc == 0 and tckc == 1:
                    captured_edges.append((tmsc_oe, tmsc_o))
                prev_tckc = tckc
                if ctx.get(dut.o_stream.valid):
                    resp = ctx.get(dut.o_stream.payload)
                    break
                await ctx.tick()

            assert captured_edges[0] == (1, 1), f"Cycle 0 should drive ~tdi=1, got {captured_edges[0]}"
            assert captured_edges[1] == (1, 0), f"Cycle 1 should drive tms=0, got {captured_edges[1]}"
            assert captured_edges[2][0] == 0, f"Cycle 2 should tri-state TMSC, got {captured_edges[2]}"
            assert resp == 0, f"expected sampled TDO=0, got {resp}"

        sim = Simulator(dut)
        sim.add_clock(1e-6)
        sim.add_testbench(testbench)
        sim.run()

    def test_escape_sequence(self):
        """Verify Escape command toggles TMSC N times while TCKC is held HIGH."""
        from amaranth.lib import io

        class DummyPorts:
            tckc = io.SimulationPort("io", 1, name="tckc")
            tmsc = io.SimulationPort("io", 1, name="tmsc")
            rst  = io.SimulationPort("io", 1, name="rst")

        ports = DummyPorts()
        dut = CJTAGComponent(ports, period_cyc=8, us_cyc=1, pin_mux=False)

        async def testbench(ctx):
            ctx.set(dut.i_stream.payload, cmd_escape(6))
            ctx.set(dut.i_stream.valid, 1)
            while not ctx.get(dut.i_stream.ready):
                await ctx.tick()
            await ctx.tick()
            ctx.set(dut.i_stream.valid, 0)

            edges_while_tckc_high = 0
            prev_tmsc = ctx.get(ports.tmsc.o)
            for _ in range(100):
                tckc = ctx.get(ports.tckc.o)
                tmsc = ctx.get(ports.tmsc.o)
                if tckc == 1 and tmsc != prev_tmsc:
                    edges_while_tckc_high += 1
                prev_tmsc = tmsc
                await ctx.tick()

            assert edges_while_tckc_high == 6, f"expected 6 edges, got {edges_while_tckc_high}"

        sim = Simulator(dut)
        sim.add_clock(1e-6)
        sim.add_testbench(testbench)
        sim.run()

    def test_bridge_tlr_reactivation_and_clock_on_read(self):
        """Verify TLR re-activation and zero-bit-shift clock-on-read TDO alignment."""
        pipe = FakePipe()
        bridge = RemoteBitbangOScan1Bridge(logging.getLogger("test"), pipe)

        # 5 clocks of TMS=1 (TLR: write(0,1,0)='2', write(1,1,0)='6'), then 1 clock TMS=0 ('0','4')
        seq = b"26" * 5 + b"04"
        asyncio.run(bridge.process_chunk(seq))
        assert bridge._tap_state == TAP_IDLE
        assert bridge._oscan1_active is True
        expected_act = build_oscan1_activation(pulse_reset=False)
        assert expected_act in bytes(pipe.sent)

        # Now simulate OpenOCD bitbang_scan:
        # IDLE -> DRSELECT(1) -> DRCAPTURE(0) -> DRSHIFT(0), then 4 bits with R before TCK=1
        pipe.sent.clear()
        pipe.recv_queue.extend([1, 0, 1, 1])  # simulated target TDO bits: 1, 0, 1, 1
        scan_seq = (
            b"26"      # DRSELECT (tms=1, tdi=0)
            b"04"      # DRCAPTURE (tms=0, tdi=0)
            b"04"      # DRSHIFT (tms=0, tdi=0)
            b"0R4"     # bit 0: tms=0, tdi=0 -> R -> TCK=1
            b"1R5"     # bit 1: tms=0, tdi=1 -> R -> TCK=1
            b"0R4"     # bit 2: tms=0, tdi=0 -> R -> TCK=1
            b"3R7"     # bit 3 (Exit1): tms=1, tdi=1 -> R -> TCK=1
        )
        resp = asyncio.run(bridge.process_chunk(scan_seq))
        assert resp == b"1011", f"expected b'1011', got {resp!r}"
        # Total FPGA OScan1 commands should be exactly 3 (state moves) + 4 (shift bits) = 7 (no double-clocking!)
        assert len(pipe.sent) == 7, f"expected 7 OScan1 commands, got {len(pipe.sent)}: {pipe.sent!r}"
        assert pipe.sent[3] == cmd_oscan1(tms=0, tdi=0, read_tdo=True)
        assert pipe.sent[4] == cmd_oscan1(tms=0, tdi=1, read_tdo=True)
        assert pipe.sent[5] == cmd_oscan1(tms=0, tdi=0, read_tdo=True)
        assert pipe.sent[6] == cmd_oscan1(tms=1, tdi=1, read_tdo=True)

    def test_idcode_decode(self):
        assert is_valid_ti_idcode(0xBB99A02F)
        assert is_valid_ti_idcode(0x0B9BE02F)
        assert not is_valid_ti_idcode(0x00000000)
        assert not is_valid_ti_idcode(0xFFFFFFFF)
        info = decode_idcode(0xBB99A02F)
        assert info["manufacturer"] == 0x017
        assert info["part"] == 0xB99A
        assert info["version"] == 0xB
        assert info["present"] is True


if __name__ == "__main__":
    unittest.main()
