"""Single-coroutine APB4 Master + 64KB Byte-Addressable AXI4 Slave Memory + Strict 4KB Checker for 10_sg_axi4_dma."""

import random
from cocotb.triggers import Timer
from common.tb_utils import safe_int

REG_GLB_CTRL  = 0x00
REG_INT_EN    = 0x04
REG_INT_STAT  = 0x08
REG_CH_STATUS = 0x0C


def ch_desc_ptr(ch: int) -> int:
    return 0x20 + ch * 0x10 + 0x00


def ch_ctrl(ch: int) -> int:
    return 0x20 + ch * 0x10 + 0x04


def ch_xfer_bytes(ch: int) -> int:
    return 0x20 + ch * 0x10 + 0x08


class DMATestbench:
    """Single-coroutine clock + APB4 CSR driver + 64KB AXI4 Slave Memory with strict 4KB & burst checks."""

    def __init__(self, dut, mem_bytes: int = 65536, half_ns: int = 5):
        self.dut = dut
        self.half_ns = half_ns
        self.mem = bytearray(((i * 37 + 13) & 0xFF) for i in range(mem_bytes))
        self.rng = random.Random(312)

        # AXI4 stall / error injection
        self.aw_ready_prob = 1.0
        self.w_ready_prob = 1.0
        self.b_delay_range = (0, 0)
        self.ar_ready_prob = 1.0
        self.r_valid_prob = 1.0
        self.err_addrs: set[int] = set()  # word-aligned addresses that return SLVERR
        self.wr_bursts: list[dict] = []
        self.rd_bursts: list[dict] = []
        self.protocol_errors: list[str] = []

        self._reset_axi_state()

    def _reset_axi_state(self):
        self.wr_active = False
        self.wr_addr = 0
        self.wr_len = 0
        self.wr_beat = 0
        self.wr_err = False
        self.b_pending = False
        self.b_delay = 0
        self.b_resp_val = 0

        self.rd_active = False
        self.rd_addr = 0
        self.rd_len = 0
        self.rd_beat = 0
        self.r_valid_cur = False
        self.r_data_cur = 0
        self.r_resp_cur = 0
        self.r_last_cur = 0

        self.held_aw = None
        self.held_w = None
        self.held_ar = None

        self.aw_rdy_cur = 0
        self.w_rdy_cur = 0
        self.b_val_cur = 0
        self.ar_rdy_cur = 0

    def write_u32(self, byte_addr: int, val: int):
        a = byte_addr % len(self.mem)
        for b in range(4):
            self.mem[a + b] = (val >> (8 * b)) & 0xFF

    def read_u32(self, byte_addr: int) -> int:
        a = byte_addr % len(self.mem)
        v = 0
        for b in range(4):
            v |= self.mem[a + b] << (8 * b)
        return v

    def write_desc(
        self,
        desc_addr: int,
        src_addr: int,
        dst_addr: int,
        byte_len: int,
        max_burst: int = 7,
        irq_on_desc: bool = False,
        next_desc: int = 0,
    ):
        ctrl = (byte_len & 0xFFFF) | ((max_burst & 0xF) << 16) | ((1 << 31) if irq_on_desc else 0)
        self.write_u32(desc_addr + 0, src_addr)
        self.write_u32(desc_addr + 4, dst_addr)
        self.write_u32(desc_addr + 8, ctrl)
        self.write_u32(desc_addr + 12, next_desc)

    def check_no_protocol_errors(self):
        assert not self.protocol_errors, "AXI4 protocol errors:\n  " + "\n  ".join(self.protocol_errors)

    def _drive_apb_idle(self):
        self.dut.psel.value = 0
        self.dut.penable.value = 0
        self.dut.pwrite.value = 0
        self.dut.paddr.value = 0
        self.dut.pwdata.value = 0
        self.dut.pstrb.value = 0
        self.dut.pprot.value = 0

    def _drive_axi_idle(self):
        self.dut.m_axi_awready.value = 0
        self.dut.m_axi_wready.value = 0
        self.dut.m_axi_bresp.value = 0
        self.dut.m_axi_bvalid.value = 0
        self.dut.m_axi_arready.value = 0
        self.dut.m_axi_rdata.value = 0
        self.dut.m_axi_rresp.value = 0
        self.dut.m_axi_rlast.value = 0
        self.dut.m_axi_rvalid.value = 0

    def _axi_drive(self):
        if safe_int(self.dut.rst_n) == 0:
            self._reset_axi_state()
            self._drive_axi_idle()
            return

        self.aw_rdy_cur = 1 if (not self.wr_active and not self.b_pending and (self.aw_ready_prob >= 1.0 or self.rng.random() < self.aw_ready_prob)) else 0
        self.w_rdy_cur = 1 if (self.wr_active and (self.w_ready_prob >= 1.0 or self.rng.random() < self.w_ready_prob)) else 0
        self.b_val_cur = 1 if (self.b_pending and self.b_delay == 0) else 0
        self.ar_rdy_cur = 1 if (not self.rd_active and (self.ar_ready_prob >= 1.0 or self.rng.random() < self.ar_ready_prob)) else 0

        if self.rd_active and not self.r_valid_cur:
            if self.r_valid_prob >= 1.0 or self.rng.random() < self.r_valid_prob:
                beat_addr = self.rd_addr + (self.rd_beat << 2)
                self.r_valid_cur = True
                self.r_last_cur = 1 if (self.rd_beat == self.rd_len) else 0
                if beat_addr in self.err_addrs:
                    self.r_resp_cur = 0b10
                    self.r_data_cur = 0xDEAD_BEEF
                else:
                    self.r_resp_cur = 0
                    self.r_data_cur = self.read_u32(beat_addr)

        self.dut.m_axi_awready.value = self.aw_rdy_cur
        self.dut.m_axi_wready.value = self.w_rdy_cur
        self.dut.m_axi_bvalid.value = self.b_val_cur
        self.dut.m_axi_bresp.value = self.b_resp_val if self.b_val_cur else 0
        self.dut.m_axi_arready.value = self.ar_rdy_cur
        self.dut.m_axi_rvalid.value = 1 if self.r_valid_cur else 0
        self.dut.m_axi_rdata.value = self.r_data_cur if self.r_valid_cur else 0
        self.dut.m_axi_rresp.value = self.r_resp_cur if self.r_valid_cur else 0
        self.dut.m_axi_rlast.value = self.r_last_cur if self.r_valid_cur else 0

    def _axi_sample_pre(self) -> dict:
        if safe_int(self.dut.rst_n) == 0:
            return {}
        s = {
            "awv": safe_int(self.dut.m_axi_awvalid),
            "awa": safe_int(self.dut.m_axi_awaddr),
            "awl": safe_int(self.dut.m_axi_awlen),
            "aws": safe_int(self.dut.m_axi_awsize),
            "awb": safe_int(self.dut.m_axi_awburst),
            "wv": safe_int(self.dut.m_axi_wvalid),
            "wd": safe_int(self.dut.m_axi_wdata),
            "ws": safe_int(self.dut.m_axi_wstrb),
            "wl": safe_int(self.dut.m_axi_wlast),
            "brdy": safe_int(self.dut.m_axi_bready),
            "arv": safe_int(self.dut.m_axi_arvalid),
            "ara": safe_int(self.dut.m_axi_araddr),
            "arl": safe_int(self.dut.m_axi_arlen),
            "ars": safe_int(self.dut.m_axi_arsize),
            "arb": safe_int(self.dut.m_axi_arburst),
            "rrdy": safe_int(self.dut.m_axi_rready),
        }

        if s["awv"]:
            tup = (s["awa"], s["awl"], s["aws"], s["awb"])
            if self.held_aw is not None and tup != self.held_aw:
                self.protocol_errors.append(f"AW changed while AWVALID=1 & AWREADY=0: {self.held_aw} -> {tup}")
            self.held_aw = None if self.aw_rdy_cur else tup
        elif self.held_aw is not None:
            self.protocol_errors.append("AWVALID dropped before AWREADY!")
            self.held_aw = None

        if s["wv"]:
            tup = (s["wd"], s["ws"], s["wl"])
            if self.held_w is not None and tup != self.held_w:
                self.protocol_errors.append(f"W changed while WVALID=1 & WREADY=0: {self.held_w} -> {tup}")
            self.held_w = None if self.w_rdy_cur else tup
        elif self.held_w is not None:
            self.protocol_errors.append("WVALID dropped before WREADY!")
            self.held_w = None

        if s["arv"]:
            tup = (s["ara"], s["arl"], s["ars"], s["arb"])
            if self.held_ar is not None and tup != self.held_ar:
                self.protocol_errors.append(f"AR changed while ARVALID=1 & ARREADY=0: {self.held_ar} -> {tup}")
            self.held_ar = None if self.ar_rdy_cur else tup
        elif self.held_ar is not None:
            self.protocol_errors.append("ARVALID dropped before ARREADY!")
            self.held_ar = None

        return s

    def _axi_update_post(self, s: dict):
        if not s:
            return
        if s["awv"] and self.aw_rdy_cur:
            if (s["awa"] & 3) != 0:
                self.protocol_errors.append(f"Unaligned AWADDR: 0x{s['awa']:08X}")
            if (s["awa"] & 0xFFF) + (s["awl"] + 1) * 4 > 4096:
                self.protocol_errors.append(f"AXI4 4KB boundary crossed on AW: addr=0x{s['awa']:08X}, len={s['awl']}")
            self.wr_active = True
            self.wr_addr = s["awa"]
            self.wr_len = s["awl"]
            self.wr_beat = 0
            self.wr_err = (s["awa"] in self.err_addrs)
            self.wr_bursts.append({"addr": s["awa"], "len": s["awl"]})

        if s["wv"] and self.w_rdy_cur:
            beat_addr = self.wr_addr + (self.wr_beat << 2)
            if beat_addr in self.err_addrs:
                self.wr_err = True
            if not self.wr_err:
                a = beat_addr % len(self.mem)
                for b in range(4):
                    if (s["ws"] >> b) & 1:
                        self.mem[a + b] = (s["wd"] >> (8 * b)) & 0xFF
            exp_last = 1 if (self.wr_beat == self.wr_len) else 0
            if s["wl"] != exp_last:
                self.protocol_errors.append(f"WLAST mismatch on beat {self.wr_beat}/{self.wr_len}")
            if self.wr_beat == self.wr_len:
                self.wr_active = False
                self.b_pending = True
                self.b_delay = self.rng.randint(*self.b_delay_range)
                self.b_resp_val = 0b10 if self.wr_err else 0b00
            else:
                self.wr_beat += 1

        if self.b_pending:
            if self.b_delay > 0:
                self.b_delay -= 1
            elif self.b_val_cur and s["brdy"]:
                self.b_pending = False

        if s["arv"] and self.ar_rdy_cur:
            if (s["ara"] & 3) != 0:
                self.protocol_errors.append(f"Unaligned ARADDR: 0x{s['ara']:08X}")
            if (s["ara"] & 0xFFF) + (s["arl"] + 1) * 4 > 4096:
                self.protocol_errors.append(f"AXI4 4KB boundary crossed on AR: addr=0x{s['ara']:08X}, len={s['arl']}")
            self.rd_active = True
            self.rd_addr = s["ara"]
            self.rd_len = s["arl"]
            self.rd_beat = 0
            self.r_valid_cur = False
            self.rd_bursts.append({"addr": s["ara"], "len": s["arl"]})

        if self.r_valid_cur and s["rrdy"]:
            self.r_valid_cur = False
            if self.rd_beat == self.rd_len:
                self.rd_active = False
            else:
                self.rd_beat += 1

    async def step_cycle(self):
        self._axi_drive()
        self.dut.clk.value = 0
        await Timer(self.half_ns, units="ns")
        s = self._axi_sample_pre()
        prdata = safe_int(self.dut.prdata)
        self.dut.clk.value = 1
        await Timer(self.half_ns, units="ns")
        self._axi_update_post(s)
        return prdata

    async def reset(self, cycles: int = 5):
        self._drive_apb_idle()
        self._drive_axi_idle()
        self._reset_axi_state()
        self.dut.clk.value = 0
        self.dut.rst_n.value = 0
        await Timer(1, units="ns")
        for _ in range(cycles):
            await self.step_cycle()
        self.dut.rst_n.value = 1
        await Timer(1, units="ns")
        for _ in range(2):
            await self.step_cycle()

    async def apb_write(self, addr: int, data: int, strb: int = 0xF):
        # SETUP
        self.dut.psel.value = 1
        self.dut.penable.value = 0
        self.dut.pwrite.value = 1
        self.dut.paddr.value = addr & 0xFF
        self.dut.pwdata.value = data & 0xFFFFFFFF
        self.dut.pstrb.value = strb & 0xF
        await self.step_cycle()
        # ACCESS
        self.dut.penable.value = 1
        await self.step_cycle()
        self.dut.psel.value = 0
        self.dut.penable.value = 0
        self.dut.pwrite.value = 0

    async def apb_read(self, addr: int) -> int:
        self.dut.psel.value = 1
        self.dut.penable.value = 0
        self.dut.pwrite.value = 0
        self.dut.paddr.value = addr & 0xFF
        await self.step_cycle()
        self.dut.penable.value = 1
        rdata = await self.step_cycle()
        self.dut.psel.value = 0
        self.dut.penable.value = 0
        return rdata

    async def wait_all_idle(self, max_cycles: int = 20000):
        for _ in range(max_cycles):
            st = await self.apb_read(REG_CH_STATUS)
            if (st & 0xF) == 0:
                return
            await self.step_cycle()
        raise AssertionError(f"DMA timed out waiting for all channels idle (CH_BUSY=0x{st:X})")
