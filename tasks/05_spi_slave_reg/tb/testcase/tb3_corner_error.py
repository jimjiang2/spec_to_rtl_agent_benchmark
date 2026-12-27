"""tb3_corner_error: Address wrap-around, unlimited burst X=300, early cs_n abort, async rst_n."""

import cocotb
from cocotb.triggers import Timer
from common.tb_utils import safe_int
from spi_master_bfm import reset_all


@cocotb.test()
async def test_address_wrap_around(dut):
    """Write/read across address boundary 253 -> 254 -> 255 -> 0 -> 1 -> 2."""
    masters = await reset_all(dut)
    for key, mask in [("m1_n1", 0xFF), ("m0_n2", 0xFFFF)]:
        m = masters[key]
        vals = [(0xA100 + i * 0x111) & mask for i in range(6)]
        await m.write_burst(253, vals)
        assert await m.read_burst(253, 6) == vals
        assert await m.read_burst(0, 3) == vals[3:]


@cocotb.test()
async def test_unlimited_length_burst_gt_depth(dut):
    """Stream X=300 words (> REG_DEPTH=256) in a single cs_n frame; verify wrap & unlimited reads."""
    masters = await reset_all(dut)
    m = masters["m3_n1"]
    total = 300
    stream = [(i * 7 + 1) & 0xFF for i in range(total)]
    await m.write_burst(0, stream)

    # Expected memory after 300 writes starting at 0 (indices 0..43 overwritten by 256..299)
    exp_mem = [0] * 256
    for i, v in enumerate(stream):
        exp_mem[i % 256] = v

    # Read 320 continuous words in a single cs_n frame!
    got = await m.read_burst(10, 320)
    exp_read = [exp_mem[(10 + i) % 256] for i in range(320)]
    assert got == exp_read, "Unlimited-length burst (X=300W / 320R) mismatch"


@cocotb.test()
async def test_early_cs_n_abort_no_corruption(dut):
    """Deassert cs_n mid-word; committed words stay intact and partial word does not corrupt target reg."""
    masters = await reset_all(dut)
    m = masters["m0_n1"]
    await m.write_burst(0x50, [0xAA, 0xBB, 0xCC, 0xDD])

    # Write 2 full words (0x11, 0x22) + 5 partial bits of 3rd word, then raise cs_n early
    await m.write_truncated(0x50, [0x11, 0x22], extra_bits=[1, 0, 1, 0, 1])

    # Expect [0x11, 0x22, 0xCC (unchanged!), 0xDD]
    got = await m.read_burst(0x50, 4)
    assert got == [0x11, 0x22, 0xCC, 0xDD], f"Early cs_n abort corrupted partial reg: got={got}"


@cocotb.test()
async def test_async_reset_clears_regs_and_recovers(dut):
    """Assert rst_n=0 after writing registers; verify all clear to 0 and subsequent R/W works."""
    masters = await reset_all(dut)
    m = masters["m2_n1"]
    await m.write_burst(0x00, [0x99, 0x88, 0x77, 0x66])
    assert await m.read_burst(0x00, 4) == [0x99, 0x88, 0x77, 0x66]

    dut.rst_n.value = 0
    await Timer(30, units="ns")
    assert safe_int(dut.m2_n1_miso) == 0
    dut.rst_n.value = 1
    await Timer(30, units="ns")

    assert await m.read_burst(0x00, 4) == [0, 0, 0, 0]
    await m.write_burst(0x00, [0x12, 0x34])
    assert await m.read_burst(0x00, 2) == [0x12, 0x34]
