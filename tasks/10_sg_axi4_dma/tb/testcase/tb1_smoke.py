"""tb1_smoke: Reset values, single aligned copy, 2-descriptor linked-list chain, 0-byte skip descriptor."""

import cocotb
from common.tb_utils import safe_int
from dma_bfm import (
    DMATestbench,
    REG_CH_STATUS,
    REG_GLB_CTRL,
    REG_INT_EN,
    REG_INT_STAT,
    ch_ctrl,
    ch_desc_ptr,
    ch_xfer_bytes,
)


@cocotb.test()
async def test_reset_values(dut):
    """Verify CSR reset values and idle outputs."""
    tb = DMATestbench(dut)
    await tb.reset()
    assert safe_int(dut.irq) == 0
    assert safe_int(dut.m_axi_awvalid) == 0
    assert safe_int(dut.m_axi_arvalid) == 0
    assert await tb.apb_read(REG_GLB_CTRL) == 0
    assert await tb.apb_read(REG_INT_STAT) == 0
    assert await tb.apb_read(REG_CH_STATUS) == 0
    assert await tb.apb_read(ch_ctrl(0)) == 0x10


@cocotb.test()
async def test_single_aligned_descriptor_copy(dut):
    """Copy 32 aligned bytes via CH0 and verify destination memory, CH_XFER_BYTES, and CH_DONE IRQ."""
    tb = DMATestbench(dut)
    await tb.reset()

    src, dst, desc = 0x0200, 0x0400, 0x0100
    expected = bytes(tb.mem[src : src + 32])
    tb.write_desc(desc, src, dst, byte_len=32, max_burst=3, next_desc=0)

    await tb.apb_write(REG_INT_EN, 0x01)
    await tb.apb_write(REG_GLB_CTRL, 0x01)
    await tb.apb_write(ch_desc_ptr(0), desc)
    await tb.apb_write(ch_ctrl(0), 0x11)  # weight=1, START=1

    await tb.wait_all_idle()
    assert bytes(tb.mem[dst : dst + 32]) == expected
    assert await tb.apb_read(ch_xfer_bytes(0)) == 32
    assert (await tb.apb_read(REG_INT_STAT)) == 0x01
    assert safe_int(dut.irq) == 1
    tb.check_no_protocol_errors()


@cocotb.test()
async def test_linked_list_2_descriptor_chain(dut):
    """Walk a 2-descriptor chain on CH1 and verify both copies and cumulative byte count."""
    tb = DMATestbench(dut)
    await tb.reset()

    d0, d1 = 0x0100, 0x0140
    s0, t0, l0 = 0x0200, 0x0800, 24
    s1, t1, l1 = 0x0300, 0x0900, 40
    exp0 = bytes(tb.mem[s0 : s0 + l0])
    exp1 = bytes(tb.mem[s1 : s1 + l1])
    tb.write_desc(d0, s0, t0, l0, max_burst=7, next_desc=d1)
    tb.write_desc(d1, s1, t1, l1, max_burst=7, next_desc=0)

    await tb.apb_write(REG_GLB_CTRL, 0x01)
    await tb.apb_write(ch_desc_ptr(1), d0)
    await tb.apb_write(ch_ctrl(1), 0x11)
    await tb.wait_all_idle()

    assert bytes(tb.mem[t0 : t0 + l0]) == exp0
    assert bytes(tb.mem[t1 : t1 + l1]) == exp1
    assert await tb.apb_read(ch_xfer_bytes(1)) == (l0 + l1)
    assert (await tb.apb_read(REG_INT_STAT)) & (1 << 1)
    tb.check_no_protocol_errors()


@cocotb.test()
async def test_zero_length_skip_descriptor(dut):
    """A 0-byte descriptor skips cleanly to NEXT_DESC without issuing data transfers."""
    tb = DMATestbench(dut)
    await tb.reset()

    d0, d1 = 0x0100, 0x0120
    s1, t1, l1 = 0x0300, 0x0600, 16
    exp1 = bytes(tb.mem[s1 : s1 + l1])
    tb.write_desc(d0, 0x0200, 0x0500, byte_len=0, max_burst=3, next_desc=d1)
    tb.write_desc(d1, s1, t1, byte_len=l1, max_burst=3, next_desc=0)

    await tb.apb_write(REG_GLB_CTRL, 0x01)
    await tb.apb_write(ch_desc_ptr(2), d0)
    await tb.apb_write(ch_ctrl(2), 0x11)
    await tb.wait_all_idle()

    assert bytes(tb.mem[t1 : t1 + l1]) == exp1
    assert await tb.apb_read(ch_xfer_bytes(2)) == l1
    tb.check_no_protocol_errors()
