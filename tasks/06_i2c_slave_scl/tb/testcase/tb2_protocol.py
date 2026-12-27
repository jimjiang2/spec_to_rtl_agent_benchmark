"""tb2_protocol: Sr write-then-read, chained multi-Sr, current-address read, full 256B sweep."""

import cocotb
from i2c_master_bfm import SLAVE_ID, reset_slave


@cocotb.test()
async def test_write_then_sr_read_different_offset(dut):
    """Write 4 bytes at 0x40, then immediately Sr-read starting at 0x40 without intermediate STOP."""
    m = await reset_slave(dut)
    # Write addr=0x40 + [0x11, 0x22, 0x33, 0x44], NO STOP -> Sr -> set addr=0x40 -> Sr -> read 4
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
    assert got == [0x11, 0x22, 0x33, 0x44], f"Sr readback mismatch: {got}"


@cocotb.test()
async def test_chained_repeated_starts_rw(dut):
    """Chain W -> Sr -> R -> Sr -> W -> Sr -> R in a single bus transaction without intermediate STOP."""
    m = await reset_slave(dut)

    # Segment 1: Write 0x60..0x62 = [0xAA, 0xBB, 0xCC]
    await m.start()
    assert await m.write_byte((SLAVE_ID << 1) | 0)
    assert await m.write_byte(0x60)
    for b in (0xAA, 0xBB, 0xCC):
        assert await m.write_byte(b)

    # Segment 2: Sr -> Write ptr=0x60 -> Sr -> Read 3 bytes
    await m.rep_start()
    assert await m.write_byte((SLAVE_ID << 1) | 0)
    assert await m.write_byte(0x60)
    await m.rep_start()
    assert await m.write_byte((SLAVE_ID << 1) | 1)
    r1 = [await m.read_byte(send_ack=(i < 2)) for i in range(3)]
    assert r1 == [0xAA, 0xBB, 0xCC], f"Segment 2 mismatch: {r1}"

    # Segment 3: Sr -> Write 0x61..0x62 = [0xDD, 0xEE]
    await m.rep_start()
    assert await m.write_byte((SLAVE_ID << 1) | 0)
    assert await m.write_byte(0x61)
    assert await m.write_byte(0xDD)
    assert await m.write_byte(0xEE)

    # Segment 4: Sr -> Write ptr=0x60 -> Sr -> Read 3 bytes -> STOP
    await m.rep_start()
    assert await m.write_byte((SLAVE_ID << 1) | 0)
    assert await m.write_byte(0x60)
    await m.rep_start()
    assert await m.write_byte((SLAVE_ID << 1) | 1)
    r2 = [await m.read_byte(send_ack=(i < 2)) for i in range(3)]
    await m.stop()
    assert r2 == [0xAA, 0xDD, 0xEE], f"Segment 4 mismatch: {r2}"


@cocotb.test()
async def test_current_address_read_auto_inc(dut):
    """Set pointer via write, then issue separate current-address reads verifying pointer auto-increment."""
    m = await reset_slave(dut)
    assert await m.write_regs(SLAVE_ID, 0x80, [0x01, 0x02, 0x03, 0x04, 0x05, 0x06])
    # Set pointer back to 0x80 (pointer-only write)
    assert await m.write_regs(SLAVE_ID, 0x80, [])
    assert await m.read_regs_current(SLAVE_ID, 2) == [0x01, 0x02]
    assert await m.read_regs_current(SLAVE_ID, 2) == [0x03, 0x04]
    assert await m.read_regs_current(SLAVE_ID, 2) == [0x05, 0x06]


@cocotb.test()
async def test_full_256_byte_register_sweep(dut):
    """Write all 256 registers in one continuous burst and read all 256 back in one continuous burst."""
    m = await reset_slave(dut)
    payload = [((i * 37 + 13) & 0xFF) for i in range(256)]
    assert await m.write_regs(SLAVE_ID, 0x00, payload)
    got = await m.read_regs_sr(SLAVE_ID, 0x00, 256)
    assert got == payload, "Full 256-byte sweep mismatch"
