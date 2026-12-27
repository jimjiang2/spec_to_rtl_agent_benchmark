"""tb2_protocol: All 16 unaligned (src[1:0] x dst[1:0]) combos, strict 4KB splitting, MAX_BURST, 4-ch WRR."""

import cocotb
from dma_bfm import (
    DMATestbench,
    REG_GLB_CTRL,
    REG_INT_STAT,
    ch_ctrl,
    ch_desc_ptr,
    ch_xfer_bytes,
)


@cocotb.test()
async def test_all_16_unaligned_src_dst_combinations(dut):
    """Exhaustively test all 16 combinations of src[1:0] x dst[1:0] with odd lengths; verify ZERO neighbor byte corruption."""
    tb = DMATestbench(dut)
    await tb.reset()
    await tb.apb_write(REG_GLB_CTRL, 0x01)

    for s_off in range(4):
        for d_off in range(4):
            src = 0x0400 + s_off
            dst = 0x0800 + d_off
            length = 19 + s_off * 3 + d_off  # odd/varied lengths 19..31
            # Fill destination guard window with sentinel 0xA5
            for k in range(dst - 8, dst + length + 8):
                tb.mem[k] = 0xA5
            exp_src = bytes(tb.mem[src : src + length])
            tb.write_desc(0x0100, src, dst, length, max_burst=3, next_desc=0)

            await tb.apb_write(REG_INT_STAT, 0xFF)
            await tb.apb_write(ch_desc_ptr(0), 0x0100)
            await tb.apb_write(ch_ctrl(0), 0x11)
            await tb.wait_all_idle()

            assert bytes(tb.mem[dst : dst + length]) == exp_src, (
                f"Unaligned copy mismatch for s_off={s_off}, d_off={d_off}, len={length}"
            )
            assert bytes(tb.mem[dst - 8 : dst]) == bytes([0xA5] * 8), (
                f"Pre-guard bytes corrupted for s_off={s_off}, d_off={d_off}"
            )
            assert bytes(tb.mem[dst + length : dst + length + 8]) == bytes([0xA5] * 8), (
                f"Post-guard bytes corrupted for s_off={s_off}, d_off={d_off}"
            )
    tb.check_no_protocol_errors()


@cocotb.test()
async def test_strict_4kb_boundary_burst_splitting(dut):
    """Copy 96 bytes straddling 4KB boundary on BOTH src (0x0FE2) and dst (0x1FE7); verify zero 4KB violations."""
    tb = DMATestbench(dut)
    await tb.reset()

    src, dst, length = 0x0FE2, 0x1FE7, 96
    exp = bytes(tb.mem[src : src + length])
    pre_guard = bytes(tb.mem[dst - 8 : dst])
    post_guard = bytes(tb.mem[dst + length : dst + length + 8])
    tb.write_desc(0x0100, src, dst, length, max_burst=15, next_desc=0)

    await tb.apb_write(REG_GLB_CTRL, 0x01)
    await tb.apb_write(ch_desc_ptr(0), 0x0100)
    await tb.apb_write(ch_ctrl(0), 0x11)
    await tb.wait_all_idle()

    assert bytes(tb.mem[dst : dst + length]) == exp
    assert bytes(tb.mem[dst - 8 : dst]) == pre_guard
    assert bytes(tb.mem[dst + length : dst + length + 8]) == post_guard
    # DMATestbench._axi_update_post explicitly flags ANY AR/AW burst crossing 4KB!
    tb.check_no_protocol_errors()


@cocotb.test()
async def test_max_burst_limit_enforced(dut):
    """Set MAX_BURST=1 (max 2 beats) and copy 40 bytes; verify every data AR/AW has len <= 1."""
    tb = DMATestbench(dut)
    await tb.reset()

    src, dst, length = 0x2000, 0x2400, 40
    exp = bytes(tb.mem[src : src + length])
    tb.write_desc(0x0100, src, dst, length, max_burst=1, next_desc=0)

    await tb.apb_write(REG_GLB_CTRL, 0x01)
    await tb.apb_write(ch_desc_ptr(0), 0x0100)
    await tb.apb_write(ch_ctrl(0), 0x11)
    await tb.wait_all_idle()

    assert bytes(tb.mem[dst : dst + length]) == exp
    # All write bursts must have awlen <= 1; data read bursts (addr >= 0x2000) must have arlen <= 1
    for wb in tb.wr_bursts:
        assert wb["len"] <= 1, f"AW burst exceeded MAX_BURST=1: {wb}"
    for rb in tb.rd_bursts:
        if rb["addr"] >= 0x2000:
            assert rb["len"] <= 1, f"Data AR burst exceeded MAX_BURST=1: {rb}"
    tb.check_no_protocol_errors()


@cocotb.test()
async def test_4channel_wrr_weighted_interleaving(dut):
    """Launch CH0 (weight=3) and CH1 (weight=1) simultaneously on large copies; verify interleaved WRR bursts."""
    tb = DMATestbench(dut)
    await tb.reset()

    # Disjoint destination ranges: CH0 -> 0x4000..0x40FF, CH1 -> 0x5000..0x50FF
    exp0 = bytes(tb.mem[0x2000 : 0x2000 + 192])
    exp1 = bytes(tb.mem[0x3000 : 0x3000 + 192])
    tb.write_desc(0x0100, 0x2000, 0x4000, 192, max_burst=3, next_desc=0)  # 12 chunks of 16B
    tb.write_desc(0x0120, 0x3000, 0x5000, 192, max_burst=3, next_desc=0)  # 12 chunks of 16B

    await tb.apb_write(ch_desc_ptr(0), 0x0100)
    await tb.apb_write(ch_desc_ptr(1), 0x0120)
    await tb.apb_write(REG_GLB_CTRL, 0x01)
    # Start both channels rapidly (CH0 weight=3, CH1 weight=1)
    await tb.apb_write(ch_ctrl(0), (3 << 4) | 1)
    await tb.apb_write(ch_ctrl(1), (1 << 4) | 1)
    await tb.wait_all_idle()

    assert bytes(tb.mem[0x4000 : 0x4000 + 192]) == exp0
    assert bytes(tb.mem[0x5000 : 0x5000 + 192]) == exp1

    # Inspect write burst order: first 12 bursts should contain BOTH CH0 (0x4xxx) and CH1 (0x5xxx)
    # with CH0 getting ~3x as many chunks as CH1 before CH0 finishes!
    owners = [0 if (wb["addr"] & 0xF000) == 0x4000 else 1 for wb in tb.wr_bursts]
    first_12 = owners[:12]
    assert 0 in first_12 and 1 in first_12, f"Channels did not interleave: {owners}"
    assert first_12.count(0) > first_12.count(1), f"WRR weight=3 vs weight=1 not respected: first_12={first_12}"
    tb.check_no_protocol_errors()
