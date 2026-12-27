"""tb2_protocol: All 4 parameterized CPOL/CPHA modes, N_BYTES=2 (16-bit), long burst X=64."""

import cocotb
from spi_master_bfm import reset_all


@cocotb.test()
async def test_all_four_cpol_cpha_modes_n1(dut):
    """Verify all 4 parameterized (CPOL, CPHA) modes with multi-byte auto-increment R/W."""
    masters = await reset_all(dut)
    for idx, key in enumerate(["m0_n1", "m1_n1", "m2_n1", "m3_n1"]):
        m = masters[key]
        base = 0x10 + idx * 0x10
        payload = [((idx + 1) * 0x17 + i * 9) & 0xFF for i in range(10)]
        await m.write_burst(base, payload)
        got = await m.read_burst(base, len(payload))
        assert got == payload, f"{key} mismatch: got={got}, exp={payload}"


@cocotb.test()
async def test_n_bytes_2_mode0(dut):
    """Verify N_BYTES=2 (16-bit reg_addr + 8-bit op + 16-bit*X data) in Mode 0."""
    masters = await reset_all(dut)
    m = masters["m0_n2"]
    payload = [0xCAFE, 0xBABE, 0x1234, 0x5678, 0x9ABC, 0xDEF0, 0x0001, 0x8000]
    await m.write_burst(0x0040, payload)
    got = await m.read_burst(0x0040, len(payload))
    assert got == payload, f"m0_n2 mismatch: got={[hex(x) for x in got]}"


@cocotb.test()
async def test_n_bytes_2_mode3(dut):
    """Verify N_BYTES=2 (16-bit reg_addr + 8-bit op + 16-bit*X data) in Mode 3 (CPOL=1, CPHA=1)."""
    masters = await reset_all(dut)
    m = masters["m3_n2"]
    payload = [0xDEAD, 0xBEEF, 0xA55A, 0x5AA5, 0x0F0F, 0xF0F0]
    await m.write_burst(0x0080, payload)
    got = await m.read_burst(0x0080, len(payload))
    assert got == payload, f"m3_n2 mismatch: got={[hex(x) for x in got]}"


@cocotb.test()
async def test_long_continuous_burst_64_words(dut):
    """Verify continuous 64-word burst write and read in a single cs_n assertion."""
    masters = await reset_all(dut)
    m = masters["m2_n1"]
    payload = [(i * 5 + 3) & 0xFF for i in range(64)]
    await m.write_burst(0x04, payload)
    got = await m.read_burst(0x04, 64)
    assert got == payload, "64-word continuous burst mismatch"
