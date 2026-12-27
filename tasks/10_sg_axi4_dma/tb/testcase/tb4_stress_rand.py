"""tb4_stress_rand: 4-channel concurrent randomized scatter-gather chains with unaligned addrs, 4KB crossings & stalls."""

import random
import cocotb
from common.tb_utils import get_seed
from dma_bfm import (
    DMATestbench,
    REG_GLB_CTRL,
    REG_INT_STAT,
    ch_ctrl,
    ch_desc_ptr,
    ch_xfer_bytes,
)


@cocotb.test()
async def test_4channel_concurrent_random_sg_chains(dut):
    """Run 4 simultaneous 3-descriptor scatter-gather chains with random unaligned src/dst, 4KB crossings, and AXI stalls."""
    rng = random.Random(get_seed())
    tb = DMATestbench(dut, mem_bytes=65536)
    tb.rng = random.Random(get_seed() + 3)
    tb.aw_ready_prob = 0.65
    tb.w_ready_prob = 0.70
    tb.ar_ready_prob = 0.65
    tb.r_valid_prob = 0.70
    tb.b_delay_range = (0, 3)
    await tb.reset()

    golden_mem = bytearray(tb.mem)
    exp_bytes = [0] * 4

    # Non-overlapping source/destination/descriptor regions per channel:
    # Descriptors: 0x0100 + ch*0x100
    # Sources:     0x1000..0x4FFF (read-only)
    # Destinations: CH0=0x5000..0x6FFF, CH1=0x7000..0x8FFF, CH2=0x9000..0xAFFF, CH3=0xB000..0xCFFF
    for ch in range(4):
        desc_base = 0x0100 + ch * 0x100
        dst_region = 0x5000 + ch * 0x2000
        for d in range(3):
            # Intentionally place descriptor 1 right across a 4KB boundary!
            if d == 1:
                src = 0x1FE0 + ch * 0x1000 + rng.randint(0, 20)
                dst = dst_region + 0x0FE0 + rng.randint(0, 20)
            else:
                src = 0x1000 + ch * 0x0800 + d * 0x0200 + rng.randint(0, 15)
                dst = dst_region + d * 0x0300 + rng.randint(0, 15)
            length = rng.randint(1, 95)
            max_b = rng.choice([0, 1, 3, 7, 15])
            nxt = (desc_base + (d + 1) * 0x20) if d < 2 else 0
            tb.write_desc(desc_base + d * 0x20, src, dst, length, max_burst=max_b, next_desc=nxt)
            # Mirror descriptor & expected copy in golden_mem
            golden_mem[desc_base + d * 0x20 : desc_base + d * 0x20 + 16] = tb.mem[
                desc_base + d * 0x20 : desc_base + d * 0x20 + 16
            ]
            golden_mem[dst : dst + length] = golden_mem[src : src + length]
            exp_bytes[ch] += length

    await tb.apb_write(REG_GLB_CTRL, 0x01)
    for ch in range(4):
        await tb.apb_write(ch_desc_ptr(ch), 0x0100 + ch * 0x100)
    for ch in range(4):
        w = ch + 1
        await tb.apb_write(ch_ctrl(ch), (w << 4) | 1)

    await tb.wait_all_idle(max_cycles=30000)

    assert (await tb.apb_read(REG_INT_STAT)) == 0x0F, "All 4 channels must report CH_DONE"
    for ch in range(4):
        got_b = await tb.apb_read(ch_xfer_bytes(ch))
        assert got_b == exp_bytes[ch], f"CH{ch} CH_XFER_BYTES mismatch: got={got_b}, exp={exp_bytes[ch]}"

    assert tb.mem == golden_mem, "Full 64KB memory diverged from byte-exact golden model!"
    tb.check_no_protocol_errors()


@cocotb.test()
async def test_random_back_to_back_restarts(dut):
    """Re-trigger all 4 channels across 4 sequential waves with varying unaligned offsets & WRR weights."""
    rng = random.Random(get_seed() + 55)
    tb = DMATestbench(dut, mem_bytes=65536)
    tb.rng = random.Random(get_seed() + 59)
    tb.aw_ready_prob = 0.75
    tb.r_valid_prob = 0.75
    await tb.reset()
    await tb.apb_write(REG_GLB_CTRL, 0x01)

    golden_mem = bytearray(tb.mem)
    for wave in range(4):
        await tb.apb_write(REG_INT_STAT, 0xFF)
        for ch in range(4):
            desc = 0x0100 + ch * 0x20
            src = 0x1200 + wave * 0x400 + ch * 0x80 + rng.randint(0, 7)
            dst = 0x6000 + wave * 0x800 + ch * 0x180 + rng.randint(0, 7)
            length = rng.randint(3, 65)
            tb.write_desc(desc, src, dst, length, max_burst=rng.choice([1, 3, 7]), next_desc=0)
            golden_mem[desc : desc + 16] = tb.mem[desc : desc + 16]
            golden_mem[dst : dst + length] = golden_mem[src : src + length]
            await tb.apb_write(ch_desc_ptr(ch), desc)
        for ch in range(4):
            await tb.apb_write(ch_ctrl(ch), (rng.randint(1, 4) << 4) | 1)
        await tb.wait_all_idle(max_cycles=15000)

    assert tb.mem == golden_mem, "Multi-wave DMA memory mismatch"
    tb.check_no_protocol_errors()
