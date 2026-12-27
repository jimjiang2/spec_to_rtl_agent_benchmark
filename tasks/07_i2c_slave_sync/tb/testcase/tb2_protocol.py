"""tb2_protocol: Multi-frequency sweep (400kHz..3MHz), Sr combined W->R, chained Sr, current read, 256B sweep."""

import cocotb
from cocotb.triggers import Timer
from i2c_sync_bfm import SLAVE_ID, setup_sync_slave


@cocotb.test()
async def test_multi_frequency_scl_sweep(dut):
    """Verify burst write & Sr read across 400 kHz, 1 MHz, 2 MHz, and 3 MHz SCL under 36 MHz clk."""
    m = await setup_sync_slave(dut, freq_key="400kHz")
    for idx, freq in enumerate(["400kHz", "1MHz", "2MHz", "3MHz"]):
        m.set_freq(freq)
        base = idx * 16
        payload = [((idx + 1) * 0x19 + i * 7) & 0xFF for i in range(8)]
        assert await m.write_regs(SLAVE_ID, base, payload), f"Write NACK at {freq}"
        got = await m.read_regs_sr(SLAVE_ID, base, 8)
        assert got == payload, f"Readback mismatch at {freq}: got={got}, exp={payload}"
    await Timer(5_000, units="ps")


@cocotb.test()
async def test_3mhz_write_then_sr_read(dut):
    """Write 4 bytes at 3 MHz without STOP, then Sr -> set ptr -> Sr -> read 4 bytes."""
    m = await setup_sync_slave(dut, freq_key="3MHz")
    await m.start()
    assert await m.write_byte((SLAVE_ID << 1) | 0)
    assert await m.write_byte(0x40)
    for b in (0x11, 0x22, 0x33, 0x44):
        assert await m.write_byte(b)

    await m.rep_start()
    assert await m.write_byte((SLAVE_ID << 1) | 0)
    assert await m.write_byte(0x40)

    await m.rep_start()
    assert await m.write_byte((SLAVE_ID << 1) | 1)
    got = [await m.read_byte(send_ack=(i < 3)) for i in range(4)]
    await m.stop()
    assert got == [0x11, 0x22, 0x33, 0x44], f"3 MHz Sr readback mismatch: {got}"
    await Timer(5_000, units="ps")


@cocotb.test()
async def test_3mhz_chained_repeated_starts(dut):
    """Chain W -> Sr -> R -> Sr -> W -> Sr -> R at max 3 MHz SCL without intermediate STOP."""
    m = await setup_sync_slave(dut, freq_key="3MHz")

    await m.start()
    assert await m.write_byte((SLAVE_ID << 1) | 0)
    assert await m.write_byte(0x60)
    for b in (0xAA, 0xBB, 0xCC):
        assert await m.write_byte(b)

    await m.rep_start()
    assert await m.write_byte((SLAVE_ID << 1) | 0)
    assert await m.write_byte(0x60)
    await m.rep_start()
    assert await m.write_byte((SLAVE_ID << 1) | 1)
    assert [await m.read_byte(send_ack=(i < 2)) for i in range(3)] == [0xAA, 0xBB, 0xCC]

    await m.rep_start()
    assert await m.write_byte((SLAVE_ID << 1) | 0)
    assert await m.write_byte(0x61)
    assert await m.write_byte(0xDD)
    assert await m.write_byte(0xEE)

    await m.rep_start()
    assert await m.write_byte((SLAVE_ID << 1) | 0)
    assert await m.write_byte(0x60)
    await m.rep_start()
    assert await m.write_byte((SLAVE_ID << 1) | 1)
    r2 = [await m.read_byte(send_ack=(i < 2)) for i in range(3)]
    await m.stop()
    assert r2 == [0xAA, 0xDD, 0xEE]
    await Timer(5_000, units="ps")


@cocotb.test()
async def test_3mhz_current_address_read(dut):
    """Pointer-only write followed by consecutive current-address reads at 3 MHz SCL."""
    m = await setup_sync_slave(dut, freq_key="3MHz")
    assert await m.write_regs(SLAVE_ID, 0x80, [0x01, 0x02, 0x03, 0x04, 0x05, 0x06])
    assert await m.write_regs(SLAVE_ID, 0x80, [])
    assert await m.read_regs_current(SLAVE_ID, 2) == [0x01, 0x02]
    assert await m.read_regs_current(SLAVE_ID, 2) == [0x03, 0x04]
    assert await m.read_regs_current(SLAVE_ID, 2) == [0x05, 0x06]
    await Timer(5_000, units="ps")


@cocotb.test()
async def test_3mhz_full_256_byte_sweep(dut):
    """Write and read all 256 registers in continuous bursts at 3 MHz SCL."""
    m = await setup_sync_slave(dut, freq_key="3MHz")
    payload = [((i * 41 + 9) & 0xFF) for i in range(256)]
    assert await m.write_regs(SLAVE_ID, 0x00, payload)
    got = await m.read_regs_sr(SLAVE_ID, 0x00, 256)
    assert got == payload, "3 MHz 256-byte sweep mismatch"
    await Timer(5_000, units="ps")
