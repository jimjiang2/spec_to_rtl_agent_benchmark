"""Reusable AXI4-Lite Master cocotb driver supporting independent AW/W ordering and backpressure."""

from cocotb.triggers import FallingEdge, RisingEdge, Timer
from common.tb_utils import safe_int


class AXILiteMaster:
    """AXI4-Lite Master BFM with configurable channel skew and ready backpressure.

    Uses a single unified cycle loop per transaction (no nested VPI edge coroutines)
    for rock-solid stability on Synopsys VCS O-2018.09 + cocotb 1.9.2.
    """

    def __init__(self, dut, clk, prefix: str = "s_axi_"):
        self.dut = dut
        self.clk = clk
        self.awaddr = getattr(dut, f"{prefix}awaddr")
        self.awprot = getattr(dut, f"{prefix}awprot")
        self.awvalid = getattr(dut, f"{prefix}awvalid")
        self.awready = getattr(dut, f"{prefix}awready")

        self.wdata = getattr(dut, f"{prefix}wdata")
        self.wstrb = getattr(dut, f"{prefix}wstrb")
        self.wvalid = getattr(dut, f"{prefix}wvalid")
        self.wready = getattr(dut, f"{prefix}wready")

        self.bresp = getattr(dut, f"{prefix}bresp")
        self.bvalid = getattr(dut, f"{prefix}bvalid")
        self.bready = getattr(dut, f"{prefix}bready")

        self.araddr = getattr(dut, f"{prefix}araddr")
        self.arprot = getattr(dut, f"{prefix}arprot")
        self.arvalid = getattr(dut, f"{prefix}arvalid")
        self.arready = getattr(dut, f"{prefix}arready")

        self.rdata = getattr(dut, f"{prefix}rdata")
        self.rresp = getattr(dut, f"{prefix}rresp")
        self.rvalid = getattr(dut, f"{prefix}rvalid")
        self.rready = getattr(dut, f"{prefix}rready")

    def init_idle(self):
        self.awaddr.value = 0
        self.awprot.value = 0
        self.awvalid.value = 0
        self.wdata.value = 0
        self.wstrb.value = 0
        self.wvalid.value = 0
        self.bready.value = 0
        self.araddr.value = 0
        self.arprot.value = 0
        self.arvalid.value = 0
        self.rready.value = 0

    async def write(
        self,
        addr: int,
        data: int,
        strb: int = 0xF,
        prot: int = 0,
        aw_delay: int = 0,
        w_delay: int = 0,
        bready_delay: int = 0,
        timeout_cycles: int = 500,
    ) -> int:
        """Issue an AXI4-Lite write with optional AW/W skew and BREADY backpressure. Returns BRESP."""
        aw_done = False
        w_done = False
        b_seen = False
        held_bresp = None
        b_rem = bready_delay

        for cyc in range(timeout_cycles):
            # Drive AW channel
            if not aw_done and cyc >= aw_delay:
                self.awaddr.value = addr & 0xFFFFFFFF
                self.awprot.value = prot & 0x7
                self.awvalid.value = 1
            else:
                self.awvalid.value = 0

            # Drive W channel
            if not w_done and cyc >= w_delay:
                self.wdata.value = data & 0xFFFFFFFF
                self.wstrb.value = strb & 0xF
                self.wvalid.value = 1
            else:
                self.wvalid.value = 0

            # Drive BREADY
            self.bready.value = 1 if b_rem == 0 else 0

            await FallingEdge(self.clk)
            aw_hs = (not aw_done) and (cyc >= aw_delay) and (safe_int(self.awready) == 1)
            w_hs = (not w_done) and (cyc >= w_delay) and (safe_int(self.wready) == 1)
            bv = safe_int(self.bvalid)
            br = safe_int(self.bresp)

            b_done = False
            if bv:
                if b_seen:
                    assert br == held_bresp, (
                        f"AXI-Lite BRESP changed while BVALID=1 & BREADY=0: was {held_bresp}, now {br}"
                    )
                else:
                    b_seen = True
                    held_bresp = br
                if b_rem == 0:
                    b_done = True
                else:
                    b_rem -= 1
            elif b_seen:
                raise AssertionError("AXI-Lite BVALID deasserted before BREADY handshake!")

            await RisingEdge(self.clk)
            await Timer(1, units="ns")

            if aw_hs:
                aw_done = True
                self.awvalid.value = 0
            if w_hs:
                w_done = True
                self.wvalid.value = 0
            if b_done:
                self.awvalid.value = 0
                self.wvalid.value = 0
                self.bready.value = 0
                assert aw_done and w_done, "BVALID completed before AW and W handshakes finished!"
                return br

        self.awvalid.value = 0
        self.wvalid.value = 0
        self.bready.value = 0
        raise AssertionError(
            f"AXI-Lite write timed out (addr=0x{addr:08X}, aw_done={aw_done}, w_done={w_done}, b_seen={b_seen})"
        )

    async def read(
        self,
        addr: int,
        prot: int = 0,
        rready_delay: int = 0,
        timeout_cycles: int = 500,
    ) -> tuple[int, int]:
        """Issue an AXI4-Lite read with optional RREADY backpressure. Returns (RDATA, RRESP)."""
        ar_done = False
        r_seen = False
        held_rdata = None
        held_rresp = None
        r_rem = rready_delay

        for _ in range(timeout_cycles):
            if not ar_done:
                self.araddr.value = addr & 0xFFFFFFFF
                self.arprot.value = prot & 0x7
                self.arvalid.value = 1
            else:
                self.arvalid.value = 0

            self.rready.value = 1 if r_rem == 0 else 0

            await FallingEdge(self.clk)
            ar_hs = (not ar_done) and (safe_int(self.arready) == 1)
            rv = safe_int(self.rvalid)
            rd = safe_int(self.rdata)
            rr = safe_int(self.rresp)

            r_done = False
            if rv:
                if r_seen:
                    assert rd == held_rdata, (
                        f"AXI-Lite RDATA changed while RVALID=1 & RREADY=0: "
                        f"was 0x{held_rdata:08X}, now 0x{rd:08X}"
                    )
                    assert rr == held_rresp, (
                        f"AXI-Lite RRESP changed while RVALID=1 & RREADY=0: "
                        f"was {held_rresp}, now {rr}"
                    )
                else:
                    r_seen = True
                    held_rdata = rd
                    held_rresp = rr
                if r_rem == 0:
                    r_done = True
                else:
                    r_rem -= 1
            elif r_seen:
                raise AssertionError("AXI-Lite RVALID deasserted before RREADY handshake!")

            await RisingEdge(self.clk)
            await Timer(1, units="ns")

            if ar_hs:
                ar_done = True
                self.arvalid.value = 0
            if r_done:
                self.arvalid.value = 0
                self.rready.value = 0
                assert ar_done, "RVALID completed before AR handshake finished!"
                return rd, rr

        self.arvalid.value = 0
        self.rready.value = 0
        raise AssertionError(f"AXI-Lite read timed out (addr=0x{addr:08X}, ar_done={ar_done}, r_seen={r_seen})")
