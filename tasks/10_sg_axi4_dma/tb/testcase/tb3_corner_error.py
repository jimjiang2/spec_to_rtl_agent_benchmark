"""tb3_corner_error: 1B/3B copies across 4KB, mid-chain ABORT isolation, AXI SLVERR isolation, stalls & reset."""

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
async def test_tiny_1byte_and_3byte_4kb_crossing_copies(dut):
    """Copy 1 byte and 3 bytes straddling 0x0FFF->0x1001 with strict guard verification."""
    tb = DMATestbench(dut)
    await tb.reset()
    await tb.apb_write(REG_GLB_CTRL, 0x01)

    for src, dst, length in [(0x0FFF, 0x2FFF, 1), (0x0FFE, 0x2FFF, 3), (0x0FFF, 0x2FFE, 3)]:
        for k in range(dst - 4, dst + length + 4):
            tb.mem[k] = 0x5A
        exp = bytes(tb.mem[src : src + length])
        tb.write_desc(0x0100, src, dst, length, max_burst=3, next_desc=0)
        await tb.apb_write(ch_desc_ptr(0), 0x0100)
        await tb.apb_write(ch_ctrl(0), 0x11)
        await tb.wait_all_idle()
        assert bytes(tb.mem[dst : dst + length]) == exp
        assert bytes(tb.mem[dst - 4 : dst]) == bytes([0x5A] * 4)
        assert bytes(tb.mem[dst + length : dst + length + 4]) == bytes([0x5A] * 4)
    tb.check_no_protocol_errors()


@cocotb.test()
async def test_mid_chain_abort_isolates_other_channels(dut):
    """Launch CH0 (long) and CH1; abort CH0 mid-transfer -> CH0 stops without CH_DONE while CH1 completes cleanly."""
    tb = DMATestbench(dut)
    await tb.reset()
    tb.aw_ready_prob = 0.7
    tb.r_valid_prob = 0.7

    exp1 = bytes(tb.mem[0x3000 : 0x3000 + 64])
    tb.write_desc(0x0100, 0x2000, 0x4000, 512, max_burst=3, next_desc=0)
    tb.write_desc(0x0120, 0x3000, 0x5000, 64, max_burst=3, next_desc=0)

    await tb.apb_write(REG_GLB_CTRL, 0x01)
    await tb.apb_write(ch_desc_ptr(0), 0x0100)
    await tb.apb_write(ch_desc_ptr(1), 0x0120)
    await tb.apb_write(ch_ctrl(0), 0x11)
    await tb.apb_write(ch_ctrl(1), 0x11)

    # Let a few bursts execute then abort CH0
    for _ in range(30):
        await tb.step_cycle()
    await tb.apb_write(ch_ctrl(0), 0x12)  # ABORT=1

    await tb.wait_all_idle()
    ist = await tb.apb_read(REG_INT_STAT)
    assert (ist & (1 << 0)) == 0, "Aborted CH0 must NOT set CH_DONE[0]"
    assert (ist & (1 << 4)) == 0, "Aborted CH0 must NOT set CH_ERR[0]"
    assert (ist & (1 << 1)) != 0, "CH1 must still complete and set CH_DONE[1]"
    assert await tb.apb_read(ch_xfer_bytes(0)) < 512, "CH0 did not abort early"
    assert bytes(tb.mem[0x5000 : 0x5000 + 64]) == exp1
    tb.check_no_protocol_errors()


@cocotb.test()
async def test_axi_slverr_isolated_to_faulting_channel(dut):
    """Inject SLVERR on CH2's source address while CH3 runs normally -> CH_ERR[2]=1, CH_DONE[3]=1."""
    tb = DMATestbench(dut)
    await tb.reset()
    tb.err_addrs.add(0x6008)

    exp3 = bytes(tb.mem[0x7000 : 0x7000 + 48])
    tb.write_desc(0x0100, 0x6000, 0x8000, 32, max_burst=3, next_desc=0)
    tb.write_desc(0x0120, 0x7000, 0x9000, 48, max_burst=3, next_desc=0)

    await tb.apb_write(REG_INT_EN, 1 << 6)  # CH_ERR_IE[2]
    await tb.apb_write(REG_GLB_CTRL, 0x01)
    await tb.apb_write(ch_desc_ptr(2), 0x0100)
    await tb.apb_write(ch_desc_ptr(3), 0x0120)
    await tb.apb_write(ch_ctrl(2), 0x11)
    await tb.apb_write(ch_ctrl(3), 0x11)
    await tb.wait_all_idle()

    ist = await tb.apb_read(REG_INT_STAT)
    assert (ist & (1 << 6)) != 0, f"Expected CH_ERR[2] set, got INT_STAT=0x{ist:02X}"
    assert (ist & (1 << 2)) == 0, "Faulting CH2 must NOT set CH_DONE[2]"
    assert (ist & (1 << 3)) != 0, "Healthy CH3 must set CH_DONE[3]"
    assert safe_int(dut.irq) == 1
    assert bytes(tb.mem[0x9000 : 0x9000 + 48]) == exp3
    tb.check_no_protocol_errors()


@cocotb.test()
async def test_heavy_stalls_and_mid_burst_reset(dut):
    """Run under heavy AXI stalls, assert reset mid-burst, and verify clean recovery."""
    tb = DMATestbench(dut)
    await tb.reset()
    tb.aw_ready_prob = 0.25
    tb.w_ready_prob = 0.25
    tb.ar_ready_prob = 0.25
    tb.r_valid_prob = 0.25
    tb.b_delay_range = (2, 5)

    tb.write_desc(0x0100, 0x2000, 0x4000, 64, max_burst=3, next_desc=0)
    await tb.apb_write(REG_GLB_CTRL, 0x01)
    await tb.apb_write(ch_desc_ptr(0), 0x0100)
    await tb.apb_write(ch_ctrl(0), 0x11)
    for _ in range(25):
        await tb.step_cycle()

    # Reset mid-flight
    tb.aw_ready_prob = tb.w_ready_prob = tb.ar_ready_prob = tb.r_valid_prob = 1.0
    tb.b_delay_range = (0, 0)
    await tb.reset()
    assert await tb.apb_read(REG_CH_STATUS) == 0

    exp = bytes(tb.mem[0x2200 : 0x2200 + 27])
    tb.write_desc(0x0100, 0x2200, 0x4201, 27, max_burst=3, next_desc=0)
    await tb.apb_write(REG_GLB_CTRL, 0x01)
    await tb.apb_write(ch_desc_ptr(0), 0x0100)
    await tb.apb_write(ch_ctrl(0), 0x11)
    await tb.wait_all_idle()
    assert bytes(tb.mem[0x4201 : 0x4201 + 27]) == exp
    tb.check_no_protocol_errors()
