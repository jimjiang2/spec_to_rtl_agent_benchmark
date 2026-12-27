"""Bit-bang I2C Master BFM for verifying 7-bit I2C Slave DUTs (wired-AND sda_bus in harness.sv)."""

from cocotb.triggers import Timer
from common.tb_utils import safe_int

SLAVE_ID = 0x50


class I2CMasterBitBang:
    """Drives scl and master_sda_oen, sampling wired-AND sda_bus with exact I2C timing."""

    def __init__(self, dut, quarter_ns: int = 125):
        self.dut = dut
        self.q_ns = quarter_ns  # full SCL period = 4 * quarter_ns

    def init_idle(self):
        self.dut.scl.value = 1
        self.dut.master_sda_oen.value = 1

    async def start(self):
        """Generate START condition from idle bus (scl=1, sda: 1->0)."""
        self.dut.master_sda_oen.value = 1
        self.dut.scl.value = 1
        await Timer(self.q_ns, units="ns")
        self.dut.master_sda_oen.value = 0  # SDA falls while SCL=1
        await Timer(self.q_ns, units="ns")
        self.dut.scl.value = 0
        await Timer(self.q_ns, units="ns")

    async def rep_start(self):
        """Generate Repeated START (Sr) while scl=0."""
        self.dut.scl.value = 0
        self.dut.master_sda_oen.value = 1  # Release SDA high while SCL=0
        await Timer(self.q_ns, units="ns")
        self.dut.scl.value = 1             # Raise SCL high
        await Timer(self.q_ns, units="ns")
        self.dut.master_sda_oen.value = 0  # SDA falls while SCL=1 -> Sr!
        await Timer(self.q_ns, units="ns")
        self.dut.scl.value = 0
        await Timer(self.q_ns, units="ns")

    async def stop(self):
        """Generate STOP condition (scl=0 -> sda=0 -> scl=1 -> sda=1)."""
        self.dut.scl.value = 0
        self.dut.master_sda_oen.value = 0
        await Timer(self.q_ns, units="ns")
        self.dut.scl.value = 1
        await Timer(self.q_ns, units="ns")
        self.dut.master_sda_oen.value = 1  # SDA rises while SCL=1 -> STOP
        await Timer(self.q_ns * 2, units="ns")

    async def write_byte(self, byte_val: int) -> bool:
        """Shift 8 bits MSB-first and sample slave ACK. Returns True if ACK (0), False if NACK (1)."""
        for i in range(7, -1, -1):
            bit = (byte_val >> i) & 1
            self.dut.scl.value = 0
            self.dut.master_sda_oen.value = bit
            await Timer(self.q_ns, units="ns")
            self.dut.scl.value = 1
            await Timer(self.q_ns * 2, units="ns")
            self.dut.scl.value = 0
            await Timer(self.q_ns, units="ns")

        # 9th clock: release SDA and sample slave ACK
        self.dut.master_sda_oen.value = 1
        await Timer(self.q_ns, units="ns")
        self.dut.scl.value = 1
        await Timer(self.q_ns, units="ns")
        ack = (safe_int(self.dut.sda_bus) == 0)
        await Timer(self.q_ns, units="ns")
        self.dut.scl.value = 0
        await Timer(self.q_ns, units="ns")
        return ack

    async def read_byte(self, send_ack: bool) -> int:
        """Read 8 bits MSB-first from slave, then send master ACK (0) or NACK (1)."""
        val = 0
        self.dut.master_sda_oen.value = 1
        for _ in range(8):
            self.dut.scl.value = 0
            await Timer(self.q_ns, units="ns")
            self.dut.scl.value = 1
            await Timer(self.q_ns, units="ns")
            b = safe_int(self.dut.sda_bus)
            val = (val << 1) | b
            await Timer(self.q_ns, units="ns")
            self.dut.scl.value = 0
            await Timer(self.q_ns, units="ns")

        # 9th clock: drive master ACK (0) or NACK (1)
        self.dut.master_sda_oen.value = 0 if send_ack else 1
        await Timer(self.q_ns, units="ns")
        self.dut.scl.value = 1
        await Timer(self.q_ns * 2, units="ns")
        self.dut.scl.value = 0
        await Timer(self.q_ns, units="ns")
        self.dut.master_sda_oen.value = 1
        return val

    async def write_regs(self, addr7: int, reg_addr: int, data_bytes: list[int], gen_stop: bool = True) -> bool:
        """Perform START + {addr7, W} + reg_addr + data_bytes + optional STOP. Returns True if all ACKed."""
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
        """Combined format: START + {addr7, W} + reg_addr + Sr + {addr7, R} + count bytes + optional STOP."""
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
        """Current-address read: START + {addr7, R} + count bytes + optional STOP."""
        await self.start()
        assert await self.write_byte((addr7 << 1) | 1), "Current-addr read NACKed"
        out = []
        for i in range(count):
            out.append(await self.read_byte(send_ack=(i < count - 1)))
        if gen_stop:
            await self.stop()
        return out


async def reset_slave(dut, quarter_ns: int = 125) -> I2CMasterBitBang:
    m = I2CMasterBitBang(dut, quarter_ns=quarter_ns)
    m.init_idle()
    dut.rst_n.value = 0
    await Timer(200, units="ns")
    dut.rst_n.value = 1
    await Timer(200, units="ns")
    return m
