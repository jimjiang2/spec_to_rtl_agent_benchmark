"""Single-coroutine I2C/SMBus Master Testbench: 7/10-bit Slaves, PEC CRC-8, Stretching, Arb, Snoop, Stuck-SDA."""

from cocotb.triggers import Timer
from common.tb_utils import safe_int

REG_CTRL       = 0x00
REG_PRESCALE   = 0x04
REG_STRETCH_TO = 0x08
REG_CMD        = 0x0C
REG_TX_DATA    = 0x10
REG_RX_DATA    = 0x14
REG_STATUS     = 0x18
REG_FIFO_LEVEL = 0x1C
REG_INT_EN     = 0x20
REG_INT_STAT   = 0x24
REG_PEC_VAL    = 0x28

CTRL_ENABLE      = 1 << 0
CTRL_TX_FIFO_CLR = 1 << 1
CTRL_RX_FIFO_CLR = 1 << 2
CTRL_BUS_CLEAR   = 1 << 3

CMD_ADDR_10BIT = 1 << 10
CMD_RW_READ    = 1 << 11
CMD_GEN_STOP   = 1 << 12
CMD_PEC_EN     = 1 << 13
CMD_START      = 1 << 31

STAT_BUSY     = 1 << 0
STAT_BUS_HOLD = 1 << 1
STAT_TX_FULL  = 1 << 2
STAT_TX_EMPTY = 1 << 3
STAT_RX_FULL  = 1 << 4
STAT_RX_EMPTY = 1 << 5
STAT_SCL_VAL  = 1 << 6
STAT_SDA_VAL  = 1 << 7
STAT_BUS_BUSY = 1 << 8

INT_DONE       = 1 << 0
INT_NACK       = 1 << 1
INT_ARB_LOST   = 1 << 2
INT_TIMEOUT    = 1 << 3
INT_PEC_ERR    = 1 << 4
INT_CLEAR_FAIL = 1 << 5


def crc8_smbus(data: list[int], init: int = 0x00) -> int:
    crc = init & 0xFF
    for b in data:
        crc ^= b & 0xFF
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if (crc & 0x80) else ((crc << 1) & 0xFF)
    return crc


def make_cmd(
    addr: int,
    length: int = 0,
    rw: int = 0,
    addr_10bit: int = 0,
    gen_stop: int = 1,
    pec_en: int = 0,
    start: int = 1,
) -> int:
    return (
        (addr & 0x3FF)
        | ((addr_10bit & 1) << 10)
        | ((rw & 1) << 11)
        | ((gen_stop & 1) << 12)
        | ((pec_en & 1) << 13)
        | ((length & 0xF) << 16)
        | ((start & 1) << 31)
    )


class I2CSlaveModel:
    """Cycle-stepped 7-bit / 10-bit I2C/SMBus Slave with PEC CRC-8, clock stretching, and NACK injection."""

    def __init__(self, addr: int, is_10bit: bool = False):
        self.addr = addr
        self.is_10bit = is_10bit
        self.mem: list[int] = [((i * 13 + addr) & 0xFF) for i in range(64)]
        self.tx_queue: list[int] = []
        self.rx_log: list[int] = []
        self.nack_addr = False
        self.nack_data_idx: int | None = None
        self.stretch_cycles = 0
        self.pec_mode = False       # When True on READ, after sending tx_queue bytes, send CRC-8 PEC byte!
        self.corrupt_pec = False    # XOR PEC byte with 0xFF to test master PEC_ERR
        self.reset_state()

    def reset_state(self):
        self.state = "IDLE"
        self.bit_cnt = 0
        self.cur_byte = 0
        self.selected = False
        self.matched_10_hi = False
        self.is_read = False
        self.tx_idx = 0
        self.rx_count = 0
        self.sda_drive = 1
        self.scl_drive = 1
        self.stretch_rem = 0
        self.pec_crc = 0
        self.pec_sent = False
        self.in_tx_ack = False

    def _next_tx_byte(self) -> int:
        if self.tx_idx < len(self.tx_queue):
            b = self.tx_queue[self.tx_idx] & 0xFF
            self.tx_idx += 1
            self.pec_crc = crc8_smbus([b], self.pec_crc)
            return b
        if self.pec_mode and not self.pec_sent:
            self.pec_sent = True
            return (self.pec_crc ^ 0xFF) if self.corrupt_pec else self.pec_crc
        b = self.mem[self.tx_idx % len(self.mem)]
        self.tx_idx += 1
        self.pec_crc = crc8_smbus([b], self.pec_crc)
        return b

    def on_start(self, is_repeated: bool):
        if not is_repeated:
            self.pec_crc = 0
            self.matched_10_hi = False
        self.state = "ADDR1"
        self.bit_cnt = 0
        self.cur_byte = 0
        self.selected = False
        self.is_read = False
        self.sda_drive = 1
        self.scl_drive = 1
        self.stretch_rem = 0
        self.rx_count = 0
        self.pec_sent = False
        self.tx_idx = 0

    def on_stop(self):
        self.reset_state()

    def on_scl_rise(self, sda: int):
        if self.state == "IDLE":
            return
        if self.state in ("ADDR1", "ADDR2", "DATA_RX"):
            self.cur_byte = ((self.cur_byte << 1) | sda) & 0xFF
            self.bit_cnt += 1
        elif self.state == "DATA_TX_MACK":
            # Master ACK=0 -> continue sending; Master NACK=1 -> stop sending
            self.in_tx_ack = (sda == 0)

    def on_scl_fall(self):
        if self.state == "IDLE":
            return
        if self.state == "ADDR1":
            if self.bit_cnt == 8:
                b = self.cur_byte
                self.bit_cnt = 0
                if not self.is_10bit:
                    if ((b >> 1) == (self.addr & 0x7F)) and not self.nack_addr:
                        self.selected = True
                        self.is_read = bool(b & 1)
                        self.pec_crc = crc8_smbus([b], self.pec_crc)
                        self.sda_drive = 0
                        self.state = "ACK_ADDR1"
                        self.stretch_rem = self.stretch_cycles
                    else:
                        self.selected = False
                        self.sda_drive = 1
                        self.state = "IDLE"
                else:
                    hi = (self.addr >> 8) & 0x3
                    if (b >> 1) == (0x78 | hi) and not self.nack_addr:
                        if (b & 1) == 0:
                            self.pec_crc = crc8_smbus([b], self.pec_crc)
                            self.sda_drive = 0
                            self.state = "ACK_ADDR1_10W"
                            self.stretch_rem = self.stretch_cycles
                        elif self.matched_10_hi:
                            self.selected = True
                            self.is_read = True
                            self.pec_crc = crc8_smbus([b], self.pec_crc)
                            self.sda_drive = 0
                            self.state = "ACK_ADDR1"
                            self.stretch_rem = self.stretch_cycles
                        else:
                            self.state = "IDLE"
                    else:
                        self.state = "IDLE"
        elif self.state == "ACK_ADDR1_10W":
            self.sda_drive = 1
            self.cur_byte = 0
            self.bit_cnt = 0
            self.state = "ADDR2"
        elif self.state == "ADDR2":
            if self.bit_cnt == 8:
                b = self.cur_byte
                self.bit_cnt = 0
                if b == (self.addr & 0xFF):
                    self.selected = True
                    self.matched_10_hi = True
                    self.is_read = False
                    self.pec_crc = crc8_smbus([b], self.pec_crc)
                    self.sda_drive = 0
                    self.state = "ACK_ADDR2"
                    self.stretch_rem = self.stretch_cycles
                else:
                    self.matched_10_hi = False
                    self.sda_drive = 1
                    self.state = "IDLE"
        elif self.state in ("ACK_ADDR1", "ACK_ADDR2"):
            if self.is_read:
                self.cur_byte = self._next_tx_byte()
                self.bit_cnt = 0
                self.sda_drive = (self.cur_byte >> 7) & 1
                self.state = "DATA_TX"
            else:
                self.sda_drive = 1
                self.cur_byte = 0
                self.bit_cnt = 0
                self.state = "DATA_RX"
        elif self.state == "DATA_RX":
            if self.bit_cnt == 8:
                b = self.cur_byte
                self.bit_cnt = 0
                if self.nack_data_idx is not None and self.rx_count == self.nack_data_idx:
                    self.sda_drive = 1
                    self.state = "IDLE"
                else:
                    self.rx_log.append(b)
                    self.pec_crc = crc8_smbus([b], self.pec_crc)
                    self.rx_count += 1
                    self.sda_drive = 0
                    self.state = "ACK_RX"
                    self.stretch_rem = self.stretch_cycles
        elif self.state == "ACK_RX":
            self.sda_drive = 1
            self.cur_byte = 0
            self.bit_cnt = 0
            self.state = "DATA_RX"
        elif self.state == "DATA_TX":
            self.bit_cnt += 1
            if self.bit_cnt < 8:
                self.sda_drive = (self.cur_byte >> (7 - self.bit_cnt)) & 1
            else:
                self.sda_drive = 1  # Release SDA for master ACK/NACK
                self.state = "DATA_TX_MACK"
        elif self.state == "DATA_TX_MACK":
            if self.in_tx_ack:
                self.cur_byte = self._next_tx_byte()
                self.bit_cnt = 0
                self.sda_drive = (self.cur_byte >> 7) & 1
                self.state = "DATA_TX"
                self.stretch_rem = self.stretch_cycles
            else:
                self.sda_drive = 1
                self.state = "IDLE"

    def tick_stretch(self, dut_scl_oen: int):
        if self.stretch_rem > 0 and dut_scl_oen == 1:
            self.scl_drive = 0
            self.stretch_rem -= 1
        else:
            self.scl_drive = 1


class I2CTestbench:
    """Single-coroutine clock + APB4 driver + multi-slave / external-master wired-AND I2C bus."""

    def __init__(self, dut, half_ns: int = 5):
        self.dut = dut
        self.half_ns = half_ns
        self.slaves: list[I2CSlaveModel] = []
        self.ext_scl = 1
        self.ext_sda = 1
        self.stuck_sda_clocks_left = 0     # >0: releases SDA after N SCL rising edges; -1: stuck forever
        self.arb_pull_on_rise_num: int | None = None
        self.scl_rise_count = 0
        self.prev_scl = 1
        self.prev_sda = 1
        self.bus_active = False

    def add_slave(self, slave: I2CSlaveModel) -> I2CSlaveModel:
        self.slaves.append(slave)
        return slave

    def _compute_bus(self):
        dut_scl = safe_int(self.dut.scl_oen)
        dut_sda = safe_int(self.dut.sda_oen)
        for s in self.slaves:
            s.tick_stretch(dut_scl)
        scl = dut_scl & self.ext_scl
        sda = dut_sda & self.ext_sda
        if self.stuck_sda_clocks_left != 0:
            sda = 0
        for s in self.slaves:
            scl &= s.scl_drive
            sda &= s.sda_drive
        self.dut.scl_i.value = scl
        self.dut.sda_i.value = sda
        return scl, sda

    def _bus_step(self):
        scl, sda = self._compute_bus()

        # Detect START / Repeated START / STOP
        if scl == 1 and self.prev_scl == 1 and sda == 0 and self.prev_sda == 1:
            is_rep = self.bus_active
            self.bus_active = True
            for s in self.slaves:
                s.on_start(is_rep)
        elif scl == 1 and self.prev_scl == 1 and sda == 1 and self.prev_sda == 0:
            self.bus_active = False
            for s in self.slaves:
                s.on_stop()
        elif scl == 1 and self.prev_scl == 0:
            self.scl_rise_count += 1
            if self.stuck_sda_clocks_left > 0:
                self.stuck_sda_clocks_left -= 1
            if self.arb_pull_on_rise_num is not None and self.scl_rise_count == self.arb_pull_on_rise_num:
                self.ext_sda = 0
            for s in self.slaves:
                s.on_scl_rise(sda)
        elif scl == 0 and self.prev_scl == 1:
            for s in self.slaves:
                s.on_scl_fall()

        # Recompute bus immediately so newly updated slave sda_drive/scl_drive is visible before posedge clk!
        scl, sda = self._compute_bus()
        self.prev_scl = scl
        self.prev_sda = sda

    async def step_cycle(self) -> int:
        self.dut.clk.value = 0
        await Timer(self.half_ns, units="ns")
        prdata = safe_int(self.dut.prdata)
        self._bus_step()
        self.dut.clk.value = 1
        await Timer(self.half_ns, units="ns")
        return prdata

    async def reset(self, cycles: int = 5):
        self.ext_scl = 1
        self.ext_sda = 1
        self.stuck_sda_clocks_left = 0
        self.arb_pull_on_rise_num = None
        self.scl_rise_count = 0
        self.prev_scl = 1
        self.prev_sda = 1
        self.bus_active = False
        for s in self.slaves:
            s.reset_state()
        self.dut.psel.value = 0
        self.dut.penable.value = 0
        self.dut.pwrite.value = 0
        self.dut.paddr.value = 0
        self.dut.pwdata.value = 0
        self.dut.pstrb.value = 0
        self.dut.pprot.value = 0
        self.dut.scl_i.value = 1
        self.dut.sda_i.value = 1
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
        self.dut.psel.value = 1
        self.dut.penable.value = 0
        self.dut.pwrite.value = 1
        self.dut.paddr.value = addr & 0xFF
        self.dut.pwdata.value = data & 0xFFFFFFFF
        self.dut.pstrb.value = strb & 0xF
        await self.step_cycle()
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

    async def wait_idle(self, max_cycles: int = 10000) -> int:
        for _ in range(max_cycles):
            st = await self.apb_read(REG_STATUS)
            if (st & STAT_BUSY) == 0:
                return await self.apb_read(REG_INT_STAT)
        raise AssertionError("Timed out waiting for I2C master BUSY to clear")

    async def drive_external_start(self, hold_cycles: int = 6):
        self.ext_scl = 1
        self.ext_sda = 1
        for _ in range(2):
            await self.step_cycle()
        self.ext_sda = 0
        for _ in range(hold_cycles):
            await self.step_cycle()
        self.ext_scl = 0
        for _ in range(hold_cycles):
            await self.step_cycle()

    async def drive_external_stop(self, hold_cycles: int = 6):
        self.ext_scl = 0
        self.ext_sda = 0
        for _ in range(2):
            await self.step_cycle()
        self.ext_scl = 1
        for _ in range(hold_cycles):
            await self.step_cycle()
        self.ext_sda = 1
        for _ in range(hold_cycles):
            await self.step_cycle()
