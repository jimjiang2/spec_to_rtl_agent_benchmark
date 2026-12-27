"""36MHz system-clock + variable-frequency (up to 3MHz SCL) I2C Master BFM for 07_i2c_slave_sync."""

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import Timer
from common.tb_utils import safe_int

SLAVE_ID = 0x50

# Exact 36 MHz system clock period: 1 / 36e6 = 27.7778 ns -> 27778 ps
CLK_36MHZ_PERIOD_PS = 27778

# Quarter-bit periods in ps for standard and high-speed SCL frequencies (T_scl = 4 * quarter_ps)
SCL_FREQ_QUARTER_PS = {
    "400kHz": 625_000,   # 2500 ns period = 400 kHz
    "1MHz":   250_000,   # 1000 ns period = 1.0 MHz
    "2MHz":   125_000,   #  500 ns period = 2.0 MHz
    "3MHz":    83_333,   #  333.332 ns period = 3.000 MHz (12x oversampling at 36 MHz clk)
}


class I2CSyncMasterBitBang:
    """Drives asynchronous SCL and master_sda_oen at configurable bus frequencies up to 3 MHz."""

    def __init__(self, dut, quarter_ps: int = SCL_FREQ_QUARTER_PS["3MHz"]):
        self.dut = dut
        self.q_ps = quarter_ps

    def set_freq(self, freq_key: str):
        self.q_ps = SCL_FREQ_QUARTER_PS[freq_key]

    def init_idle(self):
        self.dut.scl.value = 1
        self.dut.master_sda_oen.value = 1

    async def start(self):
        self.dut.master_sda_oen.value = 1
        self.dut.scl.value = 1
        await Timer(self.q_ps, units="ps")
        self.dut.master_sda_oen.value = 0  # SDA falls while SCL=1
        await Timer(self.q_ps, units="ps")
        self.dut.scl.value = 0
        await Timer(self.q_ps, units="ps")

    async def rep_start(self):
        self.dut.scl.value = 0
        self.dut.master_sda_oen.value = 1
        await Timer(self.q_ps, units="ps")
        self.dut.scl.value = 1
        await Timer(self.q_ps, units="ps")
        self.dut.master_sda_oen.value = 0  # SDA falls while SCL=1 -> Sr
        await Timer(self.q_ps, units="ps")
        self.dut.scl.value = 0
        await Timer(self.q_ps, units="ps")

    async def stop(self):
        self.dut.scl.value = 0
        self.dut.master_sda_oen.value = 0
        await Timer(self.q_ps, units="ps")
        self.dut.scl.value = 1
        await Timer(self.q_ps, units="ps")
        self.dut.master_sda_oen.value = 1  # SDA rises while SCL=1 -> STOP
        await Timer(self.q_ps * 2, units="ps")

    async def write_byte(self, byte_val: int) -> bool:
        for i in range(7, -1, -1):
            bit = (byte_val >> i) & 1
            self.dut.scl.value = 0
            self.dut.master_sda_oen.value = bit
            await Timer(self.q_ps, units="ps")
            self.dut.scl.value = 1
            await Timer(self.q_ps * 2, units="ps")
            self.dut.scl.value = 0
            await Timer(self.q_ps, units="ps")

        # 9th clock: release SDA and sample slave ACK
        self.dut.master_sda_oen.value = 1
        await Timer(self.q_ps, units="ps")
        self.dut.scl.value = 1
        await Timer(self.q_ps, units="ps")
        ack = (safe_int(self.dut.sda_bus) == 0)
        await Timer(self.q_ps, units="ps")
        self.dut.scl.value = 0
        await Timer(self.q_ps, units="ps")
        return ack

    async def read_byte(self, send_ack: bool) -> int:
        val = 0
        self.dut.master_sda_oen.value = 1
        for _ in range(8):
            self.dut.scl.value = 0
            await Timer(self.q_ps, units="ps")
            self.dut.scl.value = 1
            await Timer(self.q_ps, units="ps")
            val = (val << 1) | safe_int(self.dut.sda_bus)
            await Timer(self.q_ps, units="ps")
            self.dut.scl.value = 0
            await Timer(self.q_ps, units="ps")

        self.dut.master_sda_oen.value = 0 if send_ack else 1
        await Timer(self.q_ps, units="ps")
        self.dut.scl.value = 1
        await Timer(self.q_ps * 2, units="ps")
        self.dut.scl.value = 0
        await Timer(self.q_ps, units="ps")
        self.dut.master_sda_oen.value = 1
        return val

    async def write_regs(self, addr7: int, reg_addr: int, data_bytes: list[int], gen_stop: bool = True) -> bool:
        await self.start()
        if not await self.write_byte((addr7 << 1) | 0):
            if gen_stop:
                await self.stop()
            return False
        if not await self.write_byte(reg_addr & 0xFF):
            if gen_stop:
                await self.stop()
            return False
        for b in data_bytes:
            if not await self.write_byte(b & 0xFF):
                if gen_stop:
                    await self.stop()
                return False
        if gen_stop:
            await self.stop()
        return True

    async def read_regs_sr(self, addr7: int, reg_addr: int, count: int, gen_stop: bool = True) -> list[int]:
        await self.start()
        assert await self.write_byte((addr7 << 1) | 0), "Address(W) NACKed"
        assert await self.write_byte(reg_addr & 0xFF), "reg_addr NACKed"
        await self.rep_start()
        assert await self.write_byte((addr7 << 1) | 1), "Address(R) NACKed"
        out = []
        for i in range(count):
            out.append(await self.read_byte(send_ack=(i < count - 1)))
        if gen_stop:
            await self.stop()
        return out

    async def read_regs_current(self, addr7: int, count: int, gen_stop: bool = True) -> list[int]:
        await self.start()
        assert await self.write_byte((addr7 << 1) | 1), "Current-addr read NACKed"
        out = []
        for i in range(count):
            out.append(await self.read_byte(send_ack=(i < count - 1)))
        if gen_stop:
            await self.stop()
        return out


async def setup_sync_slave(dut, freq_key: str = "3MHz") -> I2CSyncMasterBitBang:
    """Start 36 MHz system clock, assert/release async reset off-edge, return I2C master BFM."""
    cocotb.start_soon(Clock(dut.clk, CLK_36MHZ_PERIOD_PS, units="ps").start())
    m = I2CSyncMasterBitBang(dut, quarter_ps=SCL_FREQ_QUARTER_PS[freq_key])
    m.init_idle()
    dut.rst_n.value = 0
    await Timer(200_000, units="ps")
    dut.rst_n.value = 1
    await Timer(200_000, units="ps")
    return m
