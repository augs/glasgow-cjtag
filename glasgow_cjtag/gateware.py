"""Amaranth HDL gateware for IEEE 1149.7 2-pin cJTAG (OScan1 + raw JScan0/Escape)."""

from amaranth import *
from amaranth.lib import cdc, io, stream, wiring
from amaranth.lib.wiring import In, Out

from glasgow.abstract import GlasgowPin, GlasgowSupply, PullState, glasgow_ports

__all__ = [
    "CMD_OSCAN1_BASE",
    "CMD_RAW_BASE",
    "CMD_ESCAPE_BASE",
    "CMD_RST_RELEASE",
    "CMD_RST_LOW",
    "CMD_RST_HIGH",
    "CMD_PERM_BASE",
    "CMD_WAIT_1MS",
    "CMD_WAIT_10US",
    "CMD_RELEASE_BUS",
    "CMD_PING",
    "CMD_LED_OFF",
    "CMD_LED_ON",
    "PERMUTATIONS",
    "CJTAGPorts",
    "CJTAGDetectPorts",
    "CJTAGComponent",
]

# Single-byte host -> FPGA command encodings:
#   0x00..0x07 : OScan1 3-clock bit transfer
#                  bit 0 = tdi (driven inverted ~tdi on Cycle 0)
#                  bit 1 = tms (driven on Cycle 1)
#                  bit 2 = read_tdo (if 1, emit 0x00/0x01 byte on o_stream)
CMD_OSCAN1_BASE = 0x00

#   0x10..0x17 : Raw JScan0 1-clock transfer
#                  bit 0 = tmsc_o
#                  bit 1 = tmsc_oe (1 = drive TMSC, 0 = tri-state)
#                  bit 2 = read_tmsc (if 1, emit 0x00/0x01 byte on o_stream)
CMD_RAW_BASE = 0x10

#   0x20..0x2F : IEEE 1149.7 Escape sequence (TCKC=1, toggle TMSC low-nibble edges)
CMD_ESCAPE_BASE = 0x20

#   0x30..0x32 : Control RESET_N pin (active-low open-drain by default)
CMD_RST_RELEASE = 0x30  # oe=0 (pulled high)
CMD_RST_LOW     = 0x31  # oe=1, o=0 (assert reset)
CMD_RST_HIGH    = 0x32  # oe=1, o=1 (actively drive high)

#   0x40..0x45 : Select pin permutation (only active when pin_mux=True)
CMD_PERM_BASE = 0x40

#   0x50..0x52 : Timing & bus idle
CMD_WAIT_1MS    = 0x50
CMD_WAIT_10US   = 0x51
CMD_RELEASE_BUS = 0x52  # tri-state TCKC, TMSC, and RESET_N

#   0x60       : Sync ping -> responds with 0x60 on o_stream
CMD_PING = 0x60

#   0x70..0x71 : Activity LED off/on
CMD_LED_OFF = 0x70
CMD_LED_ON  = 0x71

# (tckc_idx, tmsc_idx, rst_idx) for the 6 permutations of 3 pins
PERMUTATIONS = (
    (0, 1, 2),
    (0, 2, 1),
    (1, 0, 2),
    (1, 2, 0),
    (2, 0, 1),
    (2, 1, 0),
)


@glasgow_ports
class CJTAGPorts:
    supply: GlasgowSupply = GlasgowSupply.field(
        voltage_min=1.8, voltage_max=3.8, current_max=0.25
    )
    """configure I/O standard and power supply (CC26xx 1.8..3.8 V)"""
    tckc: io.PortLike = GlasgowPin.field(power=supply, default="A1")
    """cJTAG compact clock (TCKC)"""
    tmsc: io.PortLike = GlasgowPin.field(power=supply, default="A0", pull=PullState.Float)
    """cJTAG bidirectional test mode/data (TMSC)"""
    rst: io.PortLike | None = GlasgowPin.field(power=supply, default="A6", pull=PullState.High)
    """target active-low reset (RESET_N)"""


@glasgow_ports
class CJTAGDetectPorts:
    supply: GlasgowSupply = GlasgowSupply.field(
        voltage_min=1.8, voltage_max=3.8, current_max=0.25
    )
    """configure I/O standard and power supply (CC26xx 1.8..3.8 V)"""
    pins: io.PortLike = GlasgowPin.field(
        power=supply, width=3, default="A0,A1,A6", pull=PullState.Float
    )
    """3 target pins to test all (TCKC, TMSC, RESET_N) permutations"""


class CJTAGComponent(wiring.Component):
    i_stream: In(stream.Signature(8))
    o_stream: Out(stream.Signature(8))
    o_flush:  Out(1)

    def __init__(self, ports, *, period_cyc: int, us_cyc: int, pin_mux: bool = False):
        self._ports      = ports
        self._period_cyc = max(4, int(period_cyc))
        self._us_cyc     = max(1, int(us_cyc))
        self._pin_mux    = pin_mux

        super().__init__()

    def elaborate(self, platform):
        m = Module()

        half_cyc  = max(2, self._period_cyc // 2)
        quart_cyc = max(1, self._period_cyc // 4)
        hold_cyc  = max(1, self._period_cyc // 8)
        low_cyc   = max(1, half_cyc - hold_cyc)
        ms_cyc    = 1000 * self._us_cyc

        # Logical pin signals (active-low RESET_N handled directly as physical level)
        tckc_oe = Signal(init=0)
        tckc_o  = Signal(init=0)
        tmsc_oe = Signal(init=0)
        tmsc_o  = Signal(init=1)
        tmsc_i  = Signal()
        rst_oe  = Signal(init=0)
        rst_o   = Signal(init=0)

        perm = Signal(3, init=0)

        if self._pin_mux:
            pin_bufs = []
            pin_i_sync = Signal(3)
            for idx, port in enumerate(self._ports.pins):
                buf = io.Buffer("io", port)
                m.submodules[f"pin{idx}_buf"] = buf
                pin_bufs.append(buf)
            m.submodules += cdc.FFSynchronizer(
                Cat(b.i for b in pin_bufs), pin_i_sync
            )

            with m.Switch(perm):
                for p_idx, (i_tckc, i_tmsc, i_rst) in enumerate(PERMUTATIONS):
                    with m.Case(p_idx):
                        m.d.comb += [
                            pin_bufs[i_tckc].oe.eq(tckc_oe),
                            pin_bufs[i_tckc].o.eq(tckc_o),
                            pin_bufs[i_tmsc].oe.eq(tmsc_oe),
                            pin_bufs[i_tmsc].o.eq(tmsc_o),
                            tmsc_i.eq(pin_i_sync[i_tmsc]),
                            pin_bufs[i_rst].oe.eq(rst_oe),
                            pin_bufs[i_rst].o.eq(rst_o),
                        ]
                with m.Default():
                    m.d.comb += tmsc_i.eq(1)
        else:
            m.submodules.tckc_buf = tckc_buf = io.Buffer("io", self._ports.tckc)
            m.d.comb += [
                tckc_buf.oe.eq(tckc_oe),
                tckc_buf.o.eq(tckc_o),
            ]
            m.submodules.tmsc_buf = tmsc_buf = io.Buffer("io", self._ports.tmsc)
            m.d.comb += [
                tmsc_buf.oe.eq(tmsc_oe),
                tmsc_buf.o.eq(tmsc_o),
            ]
            m.submodules += cdc.FFSynchronizer(tmsc_buf.i, tmsc_i)

            if self._ports.rst is not None:
                m.submodules.rst_buf = rst_buf = io.Buffer("io", self._ports.rst)
                m.d.comb += [
                    rst_buf.oe.eq(rst_oe),
                    rst_buf.o.eq(rst_o),
                ]

        # Optional LED indicator (present on real Glasgow hardware, absent in some sims)
        blink = Signal(init=0)
        try:
            m.submodules.io_blink = io_blink = io.Buffer("o", platform.request("led", dir="-"))
            m.d.comb += io_blink.o.eq(blink)
        except Exception:
            pass

        timer      = Signal(range(max(ms_cyc, half_cyc) + 1))
        cmd_tdi    = Signal()
        cmd_tms    = Signal()
        cmd_rd     = Signal()
        cmd_raw_oe = Signal()
        esc_cnt    = Signal(4)
        resp_byte  = Signal(8)

        with m.FSM(name="cjtag_fsm"):
            with m.State("IDLE"):
                m.d.comb += self.o_flush.eq(~self.i_stream.valid)
                with m.If(self.i_stream.valid):
                    m.d.comb += self.i_stream.ready.eq(1)
                    pl = self.i_stream.payload

                    with m.If((pl & 0xF8) == CMD_OSCAN1_BASE):
                        # OScan1 3-clock transfer: Cycle 0 (~tdi), Cycle 1 (tms), Cycle 2 (TDO)
                        m.d.sync += [
                            cmd_tdi.eq(pl[0]),
                            cmd_tms.eq(pl[1]),
                            cmd_rd.eq(pl[2]),
                            tckc_oe.eq(1),
                            tckc_o.eq(0),
                            tmsc_oe.eq(1),
                            tmsc_o.eq(~pl[0]),
                            timer.eq(half_cyc - 1),
                        ]
                        m.next = "OSCAN-C0-LOW"

                    with m.Elif((pl & 0xF8) == CMD_RAW_BASE):
                        # Raw JScan0 1-clock transfer
                        m.d.sync += [
                            cmd_tms.eq(pl[0]),
                            cmd_raw_oe.eq(pl[1]),
                            cmd_rd.eq(pl[2]),
                            tckc_oe.eq(1),
                            tckc_o.eq(0),
                            tmsc_oe.eq(pl[1]),
                            tmsc_o.eq(pl[0]),
                            timer.eq(half_cyc - 1),
                        ]
                        m.next = "RAW-LOW"

                    with m.Elif((pl & 0xF0) == CMD_ESCAPE_BASE):
                        # Escape sequence: hold TCKC=1, toggle TMSC N edges
                        m.d.sync += [
                            esc_cnt.eq(pl[0:4]),
                            tckc_oe.eq(1),
                            tckc_o.eq(0),
                            tmsc_oe.eq(1),
                            tmsc_o.eq(1),
                            timer.eq(half_cyc - 1),
                        ]
                        m.next = "ESC-PRE"

                    with m.Elif(pl == CMD_RST_RELEASE):
                        m.d.sync += [
                            rst_oe.eq(0),
                            rst_o.eq(0),
                        ]

                    with m.Elif(pl == CMD_RST_LOW):
                        m.d.sync += [
                            rst_oe.eq(1),
                            rst_o.eq(0),
                        ]

                    with m.Elif(pl == CMD_RST_HIGH):
                        m.d.sync += [
                            rst_oe.eq(1),
                            rst_o.eq(1),
                        ]

                    with m.Elif((pl >= CMD_PERM_BASE) & (pl < CMD_PERM_BASE + 6)):
                        m.d.sync += [
                            tckc_oe.eq(0),
                            tckc_o.eq(0),
                            tmsc_oe.eq(0),
                            tmsc_o.eq(1),
                            rst_oe.eq(0),
                            rst_o.eq(0),
                            perm.eq(pl - CMD_PERM_BASE),
                            timer.eq(half_cyc - 1),
                        ]
                        m.next = "WAIT"

                    with m.Elif(pl == CMD_WAIT_1MS):
                        m.d.sync += timer.eq(ms_cyc - 1)
                        m.next = "WAIT"

                    with m.Elif(pl == CMD_WAIT_10US):
                        m.d.sync += timer.eq(10 * self._us_cyc - 1)
                        m.next = "WAIT"

                    with m.Elif(pl == CMD_RELEASE_BUS):
                        m.d.sync += [
                            tckc_oe.eq(0),
                            tckc_o.eq(0),
                            tmsc_oe.eq(0),
                            tmsc_o.eq(1),
                            rst_oe.eq(0),
                            rst_o.eq(0),
                        ]

                    with m.Elif(pl == CMD_PING):
                        m.d.sync += resp_byte.eq(CMD_PING)
                        m.next = "SEND-RESP"

                    with m.Elif(pl == CMD_LED_OFF):
                        m.d.sync += blink.eq(0)

                    with m.Elif(pl == CMD_LED_ON):
                        m.d.sync += blink.eq(1)

            # ---- OScan1 3-clock transfer ----
            # Drop TCKC first, hold for hold_cyc, then update TMSC so TMSC never
            # transitions on the exact same cycle as a TCKC falling edge.
            with m.State("OSCAN-C0-LOW"):
                with m.If(timer == 0):
                    m.d.sync += [
                        tckc_o.eq(1),
                        timer.eq(half_cyc - 1),
                    ]
                    m.next = "OSCAN-C0-HIGH"
                with m.Else():
                    m.d.sync += timer.eq(timer - 1)

            with m.State("OSCAN-C0-HIGH"):
                with m.If(timer == 0):
                    m.d.sync += [
                        tckc_o.eq(0),
                        timer.eq(hold_cyc - 1),
                    ]
                    m.next = "OSCAN-C0-HOLD"
                with m.Else():
                    m.d.sync += timer.eq(timer - 1)

            with m.State("OSCAN-C0-HOLD"):
                with m.If(timer == 0):
                    m.d.sync += [
                        tmsc_oe.eq(1),
                        tmsc_o.eq(cmd_tms),
                        timer.eq(low_cyc - 1),
                    ]
                    m.next = "OSCAN-C1-LOW"
                with m.Else():
                    m.d.sync += timer.eq(timer - 1)

            with m.State("OSCAN-C1-LOW"):
                with m.If(timer == 0):
                    m.d.sync += [
                        tckc_o.eq(1),
                        timer.eq(half_cyc - 1),
                    ]
                    m.next = "OSCAN-C1-HIGH"
                with m.Else():
                    m.d.sync += timer.eq(timer - 1)

            with m.State("OSCAN-C1-HIGH"):
                with m.If(timer == 0):
                    m.d.sync += [
                        tckc_o.eq(0),
                        timer.eq(hold_cyc - 1),
                    ]
                    m.next = "OSCAN-C1-HOLD"
                with m.Else():
                    m.d.sync += timer.eq(timer - 1)

            with m.State("OSCAN-C1-HOLD"):
                with m.If(timer == 0):
                    m.d.sync += [
                        # Tri-state TMSC for Cycle 2 turnaround so target can drive TDO
                        tmsc_oe.eq(0),
                        timer.eq(low_cyc - 1),
                    ]
                    m.next = "OSCAN-C2-LOW"
                with m.Else():
                    m.d.sync += timer.eq(timer - 1)

            with m.State("OSCAN-C2-LOW"):
                with m.If(timer == 0):
                    m.d.sync += [
                        tckc_o.eq(1),
                        timer.eq(half_cyc - 1),
                    ]
                    m.next = "OSCAN-C2-HIGH"
                with m.Else():
                    m.d.sync += timer.eq(timer - 1)

            with m.State("OSCAN-C2-HIGH"):
                with m.If(timer == quart_cyc):
                    # Sample TDO mid-HIGH
                    m.d.sync += resp_byte.eq(tmsc_i)
                with m.If(timer == 0):
                    m.d.sync += [
                        tckc_o.eq(0),
                        tmsc_oe.eq(0),
                        timer.eq(quart_cyc - 1),
                    ]
                    m.next = "OSCAN-C2-POST"
                with m.Else():
                    m.d.sync += timer.eq(timer - 1)

            with m.State("OSCAN-C2-POST"):
                # Turnaround guard after TCKC falling edge before host re-drives TMSC
                with m.If(timer == 0):
                    with m.If(cmd_rd):
                        m.next = "SEND-RESP"
                    with m.Else():
                        m.next = "IDLE"
                with m.Else():
                    m.d.sync += timer.eq(timer - 1)

            # ---- Raw JScan0 1-clock transfer ----
            with m.State("RAW-LOW"):
                with m.If(timer == 0):
                    m.d.sync += [
                        tckc_o.eq(1),
                        timer.eq(half_cyc - 1),
                    ]
                    m.next = "RAW-HIGH"
                with m.Else():
                    m.d.sync += timer.eq(timer - 1)

            with m.State("RAW-HIGH"):
                with m.If(timer == 0):
                    m.d.sync += [
                        resp_byte.eq(tmsc_i),
                        tckc_o.eq(0),
                        timer.eq(quart_cyc - 1),
                    ]
                    m.next = "RAW-POST"
                with m.Else():
                    m.d.sync += timer.eq(timer - 1)

            with m.State("RAW-POST"):
                with m.If(timer == 0):
                    with m.If(cmd_rd):
                        m.next = "SEND-RESP"
                    with m.Else():
                        m.next = "IDLE"
                with m.Else():
                    m.d.sync += timer.eq(timer - 1)

            # ---- IEEE 1149.7 Escape Sequence ----
            with m.State("ESC-PRE"):
                with m.If(timer == 0):
                    m.d.sync += [
                        tckc_o.eq(1),
                        timer.eq(half_cyc - 1),
                    ]
                    m.next = "ESC-TOGGLE"
                with m.Else():
                    m.d.sync += timer.eq(timer - 1)

            with m.State("ESC-TOGGLE"):
                with m.If(timer == 0):
                    with m.If(esc_cnt == 0):
                        m.d.sync += [
                            tckc_o.eq(0),
                            timer.eq(half_cyc - 1),
                        ]
                        m.next = "ESC-POST"
                    with m.Else():
                        m.d.sync += [
                            tmsc_o.eq(~tmsc_o),
                            esc_cnt.eq(esc_cnt - 1),
                            timer.eq(half_cyc - 1),
                        ]
                with m.Else():
                    m.d.sync += timer.eq(timer - 1)

            with m.State("ESC-POST"):
                with m.If(timer == 0):
                    m.d.sync += tmsc_oe.eq(0)
                    m.next = "IDLE"
                with m.Else():
                    m.d.sync += timer.eq(timer - 1)

            # ---- Generic Wait ----
            with m.State("WAIT"):
                with m.If(timer == 0):
                    m.next = "IDLE"
                with m.Else():
                    m.d.sync += timer.eq(timer - 1)

            # ---- Send 1-byte response ----
            with m.State("SEND-RESP"):
                m.d.comb += [
                    self.o_stream.valid.eq(1),
                    self.o_stream.payload.eq(resp_byte),
                ]
                with m.If(self.o_stream.ready):
                    m.next = "IDLE"

        return m
