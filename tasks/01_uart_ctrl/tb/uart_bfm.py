"""Single-coroutine hardened UART Testbench (fractional 16x baud, noise injection, RTS/CTS, break, timeout)."""

from cocotb.triggers import Timer
from common.tb_utils import safe_int

REG_CTRL           = 0x00
REG_BAUD_CFG       = 0x04
REG_TX_DATA        = 0x08
REG_RX_DATA        = 0x0C
REG_STATUS         = 0x10
REG_FIFO_LEVEL     = 0x14
REG_WATERMARK      = 0x18
REG_INT_EN         = 0x1C
REG_INT_STAT       = 0x20
REG_RX_TIMEOUT_CFG = 0x24

CTRL_TX_EN       = 1 << 0
CTRL_RX_EN       = 1 << 1
CTRL_W8          = 0 << 2
CTRL_W7          = 1 << 2
CTRL_W6          = 2 << 2
CTRL_W5          = 3 << 2
CTRL_P_NONE      = 0 << 4
CTRL_P_EVEN      = 1 << 4
CTRL_P_ODD       = 2 << 4
CTRL_P_MARK      = 3 << 4
CTRL_P_SPACE     = 4 << 4
CTRL_STOP_2BIT   = 1 << 7
CTRL_LOOPBACK    = 1 << 8
CTRL_AUTO_CTS    = 1 << 9
CTRL_AUTO_RTS    = 1 << 10
CTRL_RTS_FORCE   = 1 << 11
CTRL_SEND_BREAK  = 1 << 12
CTRL_TX_FIFO_CLR = 1 << 13
CTRL_RX_FIFO_CLR = 1 << 14

STAT_TX_FULL  = 1 << 0
STAT_TX_EMPTY = 1 << 1
STAT_RX_FULL  = 1 << 2
STAT_RX_EMPTY = 1 << 3
STAT_TX_BUSY  = 1 << 4
STAT_RX_BUSY  = 1 << 5

INT_TX_WM      = 1 << 0
INT_RX_WM      = 1 << 1
INT_RX_OVERRUN = 1 << 2
INT_FRAME_ERR  = 1 << 3
INT_PARITY_ERR = 1 << 4
INT_NOISE_ERR  = 1 << 5
INT_BREAK_ERR  = 1 << 6
INT_RX_TIMEOUT = 1 << 7


def baud_cfg(baud_int: int, baud_frac: int = 0) -> int:
    return ((baud_int & 0xFFF) << 4) | (baud_frac & 0xF)


def bit_cycles_from_cfg(baud_int: int, baud_frac: int = 0) -> int:
    return 16 * max(baud_int, 1) + (baud_frac & 0xF)


def calc_parity(val: int, data_bits: int, pmode: int) -> int:
    masked = val & ((1 << data_bits) - 1)
    if pmode == 1:
        return bin(masked).count("1") & 1
    if pmode == 2:
        return 1 - (bin(masked).count("1") & 1)
    if pmode == 3:
        return 1
    if pmode == 4:
        return 0
    return 0


class UARTTestbench:
    """Single-coroutine clock + APB4 driver + fractional UART serial BFM."""

    def __init__(self, dut, half_ns: int = 5):
        self.dut = dut
        self.half_ns = half_ns

    async def step_cycle(self) -> int:
        self.dut.clk.value = 0
        await Timer(self.half_ns, units="ns")
        prdata = safe_int(self.dut.prdata)
        self.dut.clk.value = 1
        await Timer(self.half_ns, units="ns")
        return prdata

    async def reset(self, cycles: int = 5):
        self.dut.psel.value = 0
        self.dut.penable.value = 0
        self.dut.pwrite.value = 0
        self.dut.paddr.value = 0
        self.dut.pwdata.value = 0
        self.dut.pstrb.value = 0
        self.dut.pprot.value = 0
        self.dut.rxd.value = 1
        self.dut.cts_n.value = 0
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

    async def drive_rx_frame(
        self,
        val: int,
        bit_cyc: int,
        data_bits: int = 8,
        pmode: int = 0,
        stop_2bit: bool = False,
        bad_parity: bool = False,
        bad_stop: bool = False,
        noise_on_data_bit: int | None = None,
        is_break: bool = False,
    ):
        """Drive a UART frame onto rxd with optional 1-tick mid-bit noise spike or break."""
        async def drive_bit(level: int, inject_noise: bool = False):
            mid = bit_cyc // 2
            for c in range(bit_cyc):
                # Inject a single-cycle spike right at sample tick 8 (mid) so 2-of-3 majority vote recovers!
                if inject_noise and c == mid:
                    self.dut.rxd.value = 1 - level
                else:
                    self.dut.rxd.value = level
                await self.step_cycle()

        if is_break:
            total_bits = 1 + data_bits + (1 if pmode != 0 else 0) + (2 if stop_2bit else 1) + 2
            self.dut.rxd.value = 0
            for _ in range(total_bits * bit_cyc):
                await self.step_cycle()
            self.dut.rxd.value = 1
            for _ in range(bit_cyc):
                await self.step_cycle()
            return

        await drive_bit(0)
        for i in range(data_bits):
            await drive_bit((val >> i) & 1, inject_noise=(noise_on_data_bit == i))
        if pmode != 0:
            p = calc_parity(val, data_bits, pmode)
            if bad_parity:
                p ^= 1
            await drive_bit(p)
        await drive_bit(0 if bad_stop else 1)
        if stop_2bit:
            await drive_bit(1)
        self.dut.rxd.value = 1

    async def capture_tx_frame(
        self,
        bit_cyc: int,
        data_bits: int = 8,
        pmode: int = 0,
        stop_2bit: bool = False,
        timeout_cycles: int = 5000,
    ) -> int:
        """Wait for start bit on txd and decode/validate one UART frame."""
        found = False
        for _ in range(timeout_cycles):
            if safe_int(self.dut.txd) == 0:
                found = True
                break
            await self.step_cycle()
        assert found, "Timed out waiting for UART TX start bit"

        # Advance to midpoint of start bit
        for _ in range(bit_cyc // 2):
            await self.step_cycle()
        assert safe_int(self.dut.txd) == 0, "TX start bit glitch"

        async def next_bit() -> int:
            for _ in range(bit_cyc):
                await self.step_cycle()
            return safe_int(self.dut.txd)

        val = 0
        for i in range(data_bits):
            val |= (await next_bit()) << i
        if pmode != 0:
            gp = await next_bit()
            ep = calc_parity(val, data_bits, pmode)
            assert gp == ep, f"TX parity mismatch for 0x{val:02X}: got {gp}, exp {ep}"
        assert await next_bit() == 1, "TX stop bit 1 expected 1"
        if stop_2bit:
            assert await next_bit() == 1, "TX stop bit 2 expected 1"
        # Finish remaining half stop bit
        for _ in range(bit_cyc - bit_cyc // 2):
            await self.step_cycle()
        return val
