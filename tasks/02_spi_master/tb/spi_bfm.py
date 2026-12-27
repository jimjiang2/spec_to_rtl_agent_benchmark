"""Single-coroutine QSPI Master Testbench & 4-Phase QSPI Flash Slave BFM."""

from cocotb.triggers import Timer
from common.tb_utils import safe_int

REG_CTRL       = 0x00
REG_CLK_DIV    = 0x04
REG_XFER_CFG   = 0x08
REG_CMD_REG    = 0x0C
REG_ADDR_REG   = 0x10
REG_DATA_LEN   = 0x14
REG_TX_DATA    = 0x18
REG_RX_DATA    = 0x1C
REG_STATUS     = 0x20
REG_FIFO_LEVEL = 0x24
REG_INT_EN     = 0x28
REG_INT_STAT   = 0x2C

CTRL_START       = 1 << 0
CTRL_CPOL        = 1 << 1
CTRL_CPHA        = 1 << 2
CTRL_LSB_FIRST   = 1 << 3
CTRL_ABORT       = 1 << 6
CTRL_TX_FIFO_CLR = 1 << 8
CTRL_RX_FIFO_CLR = 1 << 9

STAT_TX_FULL  = 1 << 0
STAT_TX_EMPTY = 1 << 1
STAT_RX_FULL  = 1 << 2
STAT_RX_EMPTY = 1 << 3
STAT_BUSY     = 1 << 4
STAT_STALLED  = 1 << 5

INT_TX_EMPTY     = 1 << 0
INT_RX_NOT_EMPTY = 1 << 1
INT_XFER_DONE    = 1 << 2
INT_FIFO_STALL   = 1 << 3

MODE_SKIP = 0
MODE_1BIT = 1
MODE_2BIT = 2
MODE_4BIT = 3

DIR_WRITE = 0
DIR_READ  = 1
DIR_FD    = 2


def xfer_cfg(
    cmd_mode: int = 0,
    addr_mode: int = 0,
    addr_bytes: int = 0,
    dummy_cyc: int = 0,
    data_mode: int = 0,
    data_dir: int = 0,
) -> int:
    return (
        (cmd_mode & 0x3)
        | ((addr_mode & 0x3) << 2)
        | ((addr_bytes & 0x7) << 4)
        | ((dummy_cyc & 0xF) << 8)
        | ((data_mode & 0x3) << 12)
        | ((data_dir & 0x3) << 14)
    )


def clk_div_val(div: int = 1, cs_setup: int = 0, cs_hold: int = 0) -> int:
    return (div & 0xFFFF) | ((cs_setup & 0xF) << 16) | ((cs_hold & 0xF) << 20)


def ctrl_val(cpol: int = 0, cpha: int = 0, lsb: int = 0, cs_sel: int = 0, start: int = 0) -> int:
    return (
        (start & 1)
        | ((cpol & 1) << 1)
        | ((cpha & 1) << 2)
        | ((lsb & 1) << 3)
        | ((cs_sel & 0x3) << 4)
    )


def _syms_per_byte(mode: int) -> int:
    return {1: 8, 2: 4, 3: 2}[mode]


def _extract_sym(byte_val: int, sym_idx: int, mode: int, lsb: int) -> int:
    if mode == 1:
        bit = (byte_val >> sym_idx) & 1 if lsb else (byte_val >> (7 - sym_idx)) & 1
        return bit << 1  # Slave drives IO[1] (MISO) in 1-bit mode
    if mode == 2:
        shift = (sym_idx * 2) if lsb else (6 - sym_idx * 2)
        return (byte_val >> shift) & 0x3
    shift = (sym_idx * 4) if lsb else (4 - sym_idx * 4)
    return (byte_val >> shift) & 0xF


def _insert_sym(cur: int, io_o: int, sym_idx: int, mode: int, lsb: int) -> int:
    if mode == 1:
        b = io_o & 1
        shift = sym_idx if lsb else (7 - sym_idx)
        return cur | (b << shift)
    if mode == 2:
        v = io_o & 0x3
        shift = (sym_idx * 2) if lsb else (6 - sym_idx * 2)
        return cur | (v << shift)
    v = io_o & 0xF
    shift = (sym_idx * 4) if lsb else (4 - sym_idx * 4)
    return cur | (v << shift)


def _expected_oe(mode: int, tx_en: bool) -> int:
    if not tx_en:
        return 0
    return {1: 0x1, 2: 0x3, 3: 0xF}[mode]


class QSPISlaveBFM:
    """Protocol-checking 4-phase QSPI Flash Slave BFM stepped synchronously by QSPITestbench."""

    def __init__(self):
        self.armed = False
        self.active = False
        self.reset_capture()

    def reset_capture(self):
        self.rx_cmd = None
        self.rx_addr = []
        self.dummy_count = 0
        self.rx_data = []
        self.cs_seen = None
        self.cs_low_cycles = 0
        self.setup_cycles = 0
        self.hold_cycles = 0
        self.first_edge_seen = False
        self.oe_errors = []
        self.sclk_edges = 0
        self.completed = False

    def arm(
        self,
        cs_sel: int,
        cpol: int,
        cpha: int,
        lsb: int,
        cmd_mode: int,
        addr_mode: int,
        addr_bytes: int,
        dummy_cyc: int,
        data_mode: int,
        data_dir: int,
        data_len: int,
        slave_tx_bytes: list[int] | None = None,
    ):
        self.armed = True
        self.active = False
        self.reset_capture()
        self.exp_cs = cs_sel
        self.cpol = cpol
        self.cpha = cpha
        self.lsb = lsb
        self.phases = []
        if cmd_mode:
            self.phases.append(("CMD", cmd_mode, 1, True, False))
        if addr_mode and addr_bytes:
            self.phases.append(("ADDR", addr_mode, min(addr_bytes, 4), True, False))
        if dummy_cyc:
            self.phases.append(("DUMMY", 1, dummy_cyc, False, False))
        if data_mode and data_len:
            eff_dir = 0 if data_dir == 3 else data_dir
            self.phases.append(("DATA", data_mode, data_len, eff_dir in (0, 2), eff_dir in (1, 2)))
        self.slave_tx = list(slave_tx_bytes or [])
        self.ph_idx = 0
        self.item_idx = 0
        self.sym_idx = 0
        self.cur_byte = 0
        self.prev_sclk = cpol
        self.prev_cs_n = 0xF
        self.prev_io_o = 0
        self.prev_io_oe = 0
        self.cycles_since_last_edge = 0

    def _drive_cur_sym(self, dut):
        if self.ph_idx < len(self.phases):
            ph_name, mode, _, _, slave_drives = self.phases[self.ph_idx]
            if ph_name == "DATA" and slave_drives:
                b = self.slave_tx[self.item_idx] if self.item_idx < len(self.slave_tx) else 0xA5
                dut.spi_io_i.value = _extract_sym(b, self.sym_idx, mode, self.lsb)
                return
        dut.spi_io_i.value = 0

    def _sample_and_check(self, io_o: int, io_oe: int):
        if self.ph_idx >= len(self.phases):
            self.oe_errors.append(f"Unexpected extra SCLK edge after all phases completed (edge #{self.sclk_edges})")
            return
        ph_name, mode, count, master_drives, _ = self.phases[self.ph_idx]
        exp_oe = _expected_oe(mode, master_drives)
        if io_oe != exp_oe:
            self.oe_errors.append(f"Phase {ph_name} item {self.item_idx} sym {self.sym_idx}: oe=0x{io_oe:X} != exp 0x{exp_oe:X}")
        if ph_name == "DUMMY":
            self.dummy_count += 1
        elif master_drives:
            self.cur_byte = _insert_sym(self.cur_byte, io_o, self.sym_idx, mode, self.lsb)

    def _advance(self):
        if self.ph_idx >= len(self.phases):
            return
        ph_name, mode, count, master_drives, _ = self.phases[self.ph_idx]
        if ph_name == "DUMMY":
            self.item_idx += 1
            if self.item_idx >= count:
                self.ph_idx += 1
                self.item_idx = 0
                self.sym_idx = 0
        else:
            self.sym_idx += 1
            if self.sym_idx >= _syms_per_byte(mode):
                if ph_name == "CMD":
                    self.rx_cmd = self.cur_byte
                elif ph_name == "ADDR":
                    self.rx_addr.append(self.cur_byte)
                elif ph_name == "DATA" and master_drives:
                    self.rx_data.append(self.cur_byte)
                self.cur_byte = 0
                self.sym_idx = 0
                self.item_idx += 1
                if self.item_idx >= count:
                    self.ph_idx += 1
                    self.item_idx = 0

    def tick(self, dut, cs_n: int, sclk: int, io_o: int, io_oe: int):
        if not self.armed:
            return
        active_mask = (~cs_n) & 0xF
        if not self.active:
            if active_mask != 0:
                assert active_mask == (1 << self.exp_cs), (
                    f"Wrong CS asserted: cs_n=0x{cs_n:X}, expected CS {self.exp_cs}"
                )
                self.active = True
                self.cs_seen = self.exp_cs
                self.cs_low_cycles = 1
                self.setup_cycles = 1
                self.prev_sclk = sclk
                self.prev_io_o = io_o
                self.prev_io_oe = io_oe
                if self.cpha == 0:
                    self._drive_cur_sym(dut)
            self.prev_cs_n = cs_n
            return

        if active_mask == 0:
            self.hold_cycles = self.cycles_since_last_edge
            self.active = False
            self.completed = True
            dut.spi_io_i.value = 0
            self.prev_cs_n = cs_n
            return

        self.cs_low_cycles += 1
        leading = (self.prev_sclk == self.cpol) and (sclk == (1 - self.cpol))
        trailing = (self.prev_sclk == (1 - self.cpol)) and (sclk == self.cpol)

        if leading:
            if not self.first_edge_seen:
                self.first_edge_seen = True
                self.setup_cycles = self.cs_low_cycles - 1
            self.sclk_edges += 1
            self.cycles_since_last_edge = 0
            if self.cpha == 0:
                self._sample_and_check(self.prev_io_o, self.prev_io_oe)
            else:
                self._drive_cur_sym(dut)
        elif trailing:
            self.cycles_since_last_edge = 0
            if self.cpha == 1:
                self._sample_and_check(self.prev_io_o, self.prev_io_oe)
                self._advance()
            else:
                self._advance()
                self._drive_cur_sym(dut)
        else:
            if not self.first_edge_seen:
                self.setup_cycles = self.cs_low_cycles
            self.cycles_since_last_edge += 1

        self.prev_sclk = sclk
        self.prev_cs_n = cs_n
        self.prev_io_o = io_o
        self.prev_io_oe = io_oe


class QSPITestbench:
    """Single-coroutine clock + Sync Register Bus + QSPI Slave BFM."""

    def __init__(self, dut, half_ns: int = 5):
        self.dut = dut
        self.half_ns = half_ns
        self.slave = QSPISlaveBFM()

    async def step_cycle(self) -> int:
        self.dut.clk.value = 0
        await Timer(self.half_ns, units="ns")
        rdata = safe_int(self.dut.reg_rdata)
        cs_n = safe_int(self.dut.spi_cs_n)
        sclk = safe_int(self.dut.spi_sclk)
        io_o = safe_int(self.dut.spi_io_o)
        io_oe = safe_int(self.dut.spi_io_oe)
        self.slave.tick(self.dut, cs_n, sclk, io_o, io_oe)
        self.dut.clk.value = 1
        await Timer(self.half_ns, units="ns")
        return rdata

    async def reset(self, cycles: int = 5):
        self.slave.armed = False
        self.slave.active = False
        self.dut.reg_valid.value = 0
        self.dut.reg_write.value = 0
        self.dut.reg_addr.value = 0
        self.dut.reg_wdata.value = 0
        self.dut.spi_io_i.value = 0
        self.dut.clk.value = 0
        self.dut.rst_n.value = 0
        await Timer(1, units="ns")
        for _ in range(cycles):
            await self.step_cycle()
        self.dut.rst_n.value = 1
        await Timer(1, units="ns")
        for _ in range(2):
            await self.step_cycle()

    async def reg_write(self, addr: int, data: int):
        self.dut.reg_valid.value = 1
        self.dut.reg_write.value = 1
        self.dut.reg_addr.value = addr & 0xFF
        self.dut.reg_wdata.value = data & 0xFFFFFFFF
        await self.step_cycle()
        self.dut.reg_valid.value = 0
        self.dut.reg_write.value = 0

    async def reg_read(self, addr: int) -> int:
        self.dut.reg_valid.value = 1
        self.dut.reg_write.value = 0
        self.dut.reg_addr.value = addr & 0xFF
        rdata = await self.step_cycle()
        self.dut.reg_valid.value = 0
        return rdata

    async def wait_done(self, max_cycles: int = 50000):
        for _ in range(max_cycles):
            st = await self.reg_read(REG_STATUS)
            if (st & STAT_BUSY) == 0:
                await self.step_cycle()
                return
        raise AssertionError("Timed out waiting for QSPI master BUSY to clear")

    async def run_transaction(
        self,
        *,
        cpol: int = 0,
        cpha: int = 0,
        lsb: int = 0,
        cs_sel: int = 0,
        div: int = 1,
        cs_setup: int = 0,
        cs_hold: int = 0,
        cmd_mode: int = 0,
        cmd: int = 0,
        addr_mode: int = 0,
        addr_bytes: int = 0,
        addr: int = 0,
        dummy_cyc: int = 0,
        data_mode: int = 0,
        data_dir: int = 0,
        tx_bytes: list[int] | None = None,
        slave_tx_bytes: list[int] | None = None,
        data_len: int | None = None,
        stream_push_delay: int = 0,
        stream_pop_delay: int = 0,
    ) -> list[int]:
        """Run a full 4-phase QSPI transaction with optional live FIFO streaming for >16B bursts."""
        tx_list = list(tx_bytes or [])
        slv_list = list(slave_tx_bytes or [])
        if data_len is None:
            if data_dir == DIR_READ:
                data_len = len(slv_list)
            else:
                data_len = len(tx_list)

        await self.reg_write(REG_CLK_DIV, clk_div_val(div, cs_setup, cs_hold))
        await self.reg_write(REG_XFER_CFG, xfer_cfg(cmd_mode, addr_mode, addr_bytes, dummy_cyc, data_mode, data_dir))
        await self.reg_write(REG_CMD_REG, cmd)
        await self.reg_write(REG_ADDR_REG, addr)
        await self.reg_write(REG_DATA_LEN, data_len)

        # Pre-load initial TX bytes (up to 16 or fewer if testing TX-empty live stall)
        tx_idx = 0
        preload_lim = min(len(tx_list), 16 if stream_push_delay == 0 else min(len(tx_list), 6))
        if data_mode and data_len and data_dir in (DIR_WRITE, DIR_FD):
            while tx_idx < preload_lim:
                await self.reg_write(REG_TX_DATA, tx_list[tx_idx])
                tx_idx += 1

        self.slave.arm(
            cs_sel=cs_sel,
            cpol=cpol,
            cpha=cpha,
            lsb=lsb,
            cmd_mode=cmd_mode,
            addr_mode=addr_mode,
            addr_bytes=addr_bytes,
            dummy_cyc=dummy_cyc,
            data_mode=data_mode,
            data_dir=data_dir,
            data_len=data_len,
            slave_tx_bytes=slv_list,
        )

        # Clear sticky done before start
        await self.reg_write(REG_INT_STAT, INT_XFER_DONE)
        await self.reg_write(REG_CTRL, ctrl_val(cpol, cpha, lsb, cs_sel, start=1))

        rx_out: list[int] = []
        saw_stall = False
        stall_wait = 0

        for _ in range(100000):
            st = await self.reg_read(REG_STATUS)
            if st & STAT_STALLED:
                saw_stall = True
                stall_wait += 1
            else:
                stall_wait = 0

            # Stream TX if needed
            if data_mode and data_dir in (DIR_WRITE, DIR_FD) and tx_idx < len(tx_list):
                if (st & STAT_TX_FULL) == 0:
                    if stream_push_delay == 0 or stall_wait >= stream_push_delay:
                        await self.reg_write(REG_TX_DATA, tx_list[tx_idx])
                        tx_idx += 1
                        stall_wait = 0

            # Stream RX if needed
            if data_mode and data_dir in (DIR_READ, DIR_FD) and (st & STAT_RX_EMPTY) == 0:
                if stream_pop_delay == 0 or (st & STAT_BUSY) == 0 or stall_wait >= stream_pop_delay:
                    rx_out.append(await self.reg_read(REG_RX_DATA) & 0xFF)
                    stall_wait = 0

            if (st & STAT_BUSY) == 0:
                break

        # Drain any remaining RX bytes
        for _ in range(32):
            st = await self.reg_read(REG_STATUS)
            if st & STAT_RX_EMPTY:
                break
            rx_out.append(await self.reg_read(REG_RX_DATA) & 0xFF)

        await self.step_cycle()
        assert not self.slave.oe_errors, f"QSPI OE/protocol errors: {self.slave.oe_errors[:5]}"
        self.last_saw_stall = saw_stall
        return rx_out
