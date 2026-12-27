"""Reusable APB4 Master cocotb driver with deterministic VCS timing."""

from cocotb.triggers import FallingEdge, RisingEdge, Timer
from common.tb_utils import safe_int


class APBMaster:
    """APB4 Master BFM.

    Timing convention (race-free in VCS + cocotb):
      - All master outputs are driven 1ns after a RisingEdge(clk).
      - All slave outputs (pready, prdata, pslverr) are sampled at FallingEdge(clk)
        (mid-cycle before the capturing RisingEdge).
    """

    def __init__(self, dut, clk, prefix: str = "p"):
        self.dut = dut
        self.clk = clk
        self.psel = getattr(dut, f"{prefix}sel")
        self.penable = getattr(dut, f"{prefix}enable")
        self.pwrite = getattr(dut, f"{prefix}write")
        self.paddr = getattr(dut, f"{prefix}addr")
        self.pwdata = getattr(dut, f"{prefix}wdata")
        self.pstrb = getattr(dut, f"{prefix}strb", None)
        self.pprot = getattr(dut, f"{prefix}prot", None)
        self.pready = getattr(dut, f"{prefix}ready")
        self.prdata = getattr(dut, f"{prefix}rdata")
        self.pslverr = getattr(dut, f"{prefix}slverr", None)

    def init_idle(self):
        """Drive idle values onto APB master outputs."""
        self.psel.value = 0
        self.penable.value = 0
        self.pwrite.value = 0
        self.paddr.value = 0
        self.pwdata.value = 0
        if self.pstrb is not None:
            self.pstrb.value = 0
        if self.pprot is not None:
            self.pprot.value = 0

    async def write(
        self,
        addr: int,
        data: int,
        strb: int = 0xF,
        prot: int = 0,
        timeout_cycles: int = 500,
        idle_cycles: int = 0,
    ) -> int:
        """Perform a single APB4 write transaction. Returns pslverr (0 or 1)."""
        # SETUP phase (assumes caller is positioned 1ns after posedge)
        self.psel.value = 1
        self.penable.value = 0
        self.pwrite.value = 1
        self.paddr.value = addr
        self.pwdata.value = data & 0xFFFFFFFF
        if self.pstrb is not None:
            self.pstrb.value = strb & 0xF
        if self.pprot is not None:
            self.pprot.value = prot & 0x7

        await RisingEdge(self.clk)
        await Timer(1, units="ns")

        # ACCESS phase
        self.penable.value = 1

        slverr = 0
        for _ in range(timeout_cycles):
            await FallingEdge(self.clk)
            ready = safe_int(self.pready)
            if ready:
                slverr = safe_int(self.pslverr) if self.pslverr is not None else 0
                await RisingEdge(self.clk)
                await Timer(1, units="ns")
                self.psel.value = 0
                self.penable.value = 0
                self.pwrite.value = 0
                for _ in range(idle_cycles):
                    await RisingEdge(self.clk)
                    await Timer(1, units="ns")
                return slverr
            await RisingEdge(self.clk)
            await Timer(1, units="ns")

        self.init_idle()
        raise AssertionError(f"APB write to 0x{addr:08X} timed out waiting for pready")

    async def read(
        self,
        addr: int,
        prot: int = 0,
        timeout_cycles: int = 500,
        idle_cycles: int = 0,
    ) -> tuple[int, int]:
        """Perform a single APB4 read transaction. Returns (prdata, pslverr)."""
        # SETUP phase
        self.psel.value = 1
        self.penable.value = 0
        self.pwrite.value = 0
        self.paddr.value = addr
        self.pwdata.value = 0
        if self.pstrb is not None:
            self.pstrb.value = 0
        if self.pprot is not None:
            self.pprot.value = prot & 0x7

        await RisingEdge(self.clk)
        await Timer(1, units="ns")

        # ACCESS phase
        self.penable.value = 1

        for _ in range(timeout_cycles):
            await FallingEdge(self.clk)
            ready = safe_int(self.pready)
            if ready:
                rdata = safe_int(self.prdata)
                slverr = safe_int(self.pslverr) if self.pslverr is not None else 0
                await RisingEdge(self.clk)
                await Timer(1, units="ns")
                self.psel.value = 0
                self.penable.value = 0
                for _ in range(idle_cycles):
                    await RisingEdge(self.clk)
                    await Timer(1, units="ns")
                return rdata, slverr
            await RisingEdge(self.clk)
            await Timer(1, units="ns")

        self.init_idle()
        raise AssertionError(f"APB read from 0x{addr:08X} timed out waiting for pready")

    async def write_ok(self, addr: int, data: int, strb: int = 0xF, prot: int = 0) -> None:
        err = await self.write(addr, data, strb=strb, prot=prot)
        assert err == 0, f"Unexpected APB PSLVERR=1 on write addr=0x{addr:X} data=0x{data:X}"

    async def read_ok(self, addr: int, prot: int = 0) -> int:
        data, err = await self.read(addr, prot=prot)
        assert err == 0, f"Unexpected APB PSLVERR=1 on read addr=0x{addr:X}"
        return data
