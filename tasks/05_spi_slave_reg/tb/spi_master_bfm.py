"""4-Mode Parameterized SPI Master Bit-Bang BFM for 05_spi_slave_reg."""

from cocotb.triggers import Timer
from common.tb_utils import safe_int

OP_WRITE = 0x00
OP_READ  = 0x01


class SPIMasterBFM:
    """Drives a single spi_slave_reg instance with exact CPOL/CPHA timing."""

    def __init__(self, dut, prefix: str, cpol: int, cpha: int, n_bytes: int, half_period_ns: int = 20):
        self.sclk = getattr(dut, f"{prefix}_sclk")
        self.cs_n = getattr(dut, f"{prefix}_cs_n")
        self.mosi = getattr(dut, f"{prefix}_mosi")
        self.miso = getattr(dut, f"{prefix}_miso")
        self.cpol = cpol
        self.cpha = cpha
        self.n_bytes = n_bytes
        self.word_bits = 8 * n_bytes
        self.half_ns = half_period_ns

    def init_idle(self):
        self.cs_n.value = 1
        self.sclk.value = self.cpol
        self.mosi.value = 0

    async def _transfer_bits(self, tx_bits: list[int]) -> list[int]:
        """Shift a list of MSB-first bits while cs_n is already low. Returns sampled MISO bits."""
        rx_bits: list[int] = []
        leading_val = 1 - self.cpol
        trailing_val = self.cpol

        for b in tx_bits:
            if self.cpha == 0:
                # Drive MOSI before leading edge
                self.mosi.value = b
                await Timer(self.half_ns, units="ns")
                # Leading edge -> sample MISO
                self.sclk.value = leading_val
                await Timer(self.half_ns // 2, units="ns")
                rx_bits.append(safe_int(self.miso))
                await Timer(self.half_ns - self.half_ns // 2, units="ns")
                # Trailing edge
                self.sclk.value = trailing_val
            else:
                # Leading edge -> drive MOSI
                self.sclk.value = leading_val
                self.mosi.value = b
                await Timer(self.half_ns, units="ns")
                # Trailing edge -> sample MISO
                self.sclk.value = trailing_val
                await Timer(self.half_ns // 2, units="ns")
                rx_bits.append(safe_int(self.miso))
                await Timer(self.half_ns - self.half_ns // 2, units="ns")
        return rx_bits

    @staticmethod
    def _int_to_bits(val: int, width: int) -> list[int]:
        return [(val >> (width - 1 - i)) & 1 for i in range(width)]

    @staticmethod
    def _bits_to_int(bits: list[int]) -> int:
        v = 0
        for b in bits:
            v = (v << 1) | (b & 1)
        return v

    async def write_burst(self, start_addr: int, words: list[int], op: int = OP_WRITE):
        """Send reg_addr(8*N) + op(8b) + words(8*N*X) under a single cs_n low frame."""
        self.sclk.value = self.cpol
        self.cs_n.value = 0
        await Timer(self.half_ns, units="ns")

        bits = self._int_to_bits(start_addr, self.word_bits)
        bits += self._int_to_bits(op, 8)
        for w in words:
            bits += self._int_to_bits(w, self.word_bits)

        rx = await self._transfer_bits(bits)
        await Timer(self.half_ns, units="ns")
        self.cs_n.value = 1
        self.mosi.value = 0
        await Timer(self.half_ns, units="ns")
        return rx

    async def read_burst(self, start_addr: int, count: int, op: int = OP_READ) -> list[int]:
        """Send reg_addr(8*N) + op(8b) + dummy clocks for `count` words; return read words."""
        self.sclk.value = self.cpol
        self.cs_n.value = 0
        await Timer(self.half_ns, units="ns")

        hdr = self._int_to_bits(start_addr, self.word_bits) + self._int_to_bits(op, 8)
        dummy = [0] * (count * self.word_bits)
        rx_all = await self._transfer_bits(hdr + dummy)

        await Timer(self.half_ns, units="ns")
        self.cs_n.value = 1
        self.mosi.value = 0
        await Timer(self.half_ns, units="ns")

        data_bits = rx_all[len(hdr):]
        words = []
        for i in range(count):
            chunk = data_bits[i * self.word_bits : (i + 1) * self.word_bits]
            words.append(self._bits_to_int(chunk))
        return words

    async def write_truncated(self, start_addr: int, full_words: list[int], extra_bits: list[int]):
        """Write full_words followed by incomplete extra_bits, then deassert cs_n early."""
        self.sclk.value = self.cpol
        self.cs_n.value = 0
        await Timer(self.half_ns, units="ns")

        bits = self._int_to_bits(start_addr, self.word_bits) + self._int_to_bits(OP_WRITE, 8)
        for w in full_words:
            bits += self._int_to_bits(w, self.word_bits)
        bits += extra_bits

        await self._transfer_bits(bits)
        await Timer(self.half_ns, units="ns")
        self.cs_n.value = 1
        self.mosi.value = 0
        await Timer(self.half_ns, units="ns")


def init_all_masters(dut) -> dict[str, SPIMasterBFM]:
    specs = [
        ("m0_n1", 0, 0, 1),
        ("m1_n1", 0, 1, 1),
        ("m2_n1", 1, 0, 1),
        ("m3_n1", 1, 1, 1),
        ("m0_n2", 0, 0, 2),
        ("m3_n2", 1, 1, 2),
    ]
    masters = {}
    for name, cpol, cpha, n_bytes in specs:
        m = SPIMasterBFM(dut, name, cpol=cpol, cpha=cpha, n_bytes=n_bytes)
        m.init_idle()
        masters[name] = m
    return masters


async def reset_all(dut):
    masters = init_all_masters(dut)
    dut.rst_n.value = 0
    await Timer(50, units="ns")
    dut.rst_n.value = 1
    await Timer(50, units="ns")
    return masters
