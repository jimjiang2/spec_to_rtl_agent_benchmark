"""tb3_corner_error: Uncorrectable >8 errors (preserve raw bytes), heavy stalls/stability, recovery, async reset."""

import random
import cocotb
from common.tb_utils import safe_int
from rs_bfm import RSTestbench, inject_errors, rs_encode


@cocotb.test()
async def test_uncorrectable_gt8_errors_preserve_raw_bytes(dut):
    """9, 10, 12, and 16 byte errors MUST assert out_uncorr=1, out_err_cnt=0, and pass raw rx bytes unmodified!"""
    tb = RSTestbench(dut)
    await tb.reset()
    rng = random.Random(150301)
    for nu in (9, 10, 12, 16):
        cw = rs_encode([rng.randint(0, 255) for _ in range(239)])
        errs = {p: rng.randint(1, 255) for p in rng.sample(range(255), nu)}
        rx = inject_errors(cw, errs)
        got, ec, uc = await tb.decode_codeword(rx)
        assert uc == 1, f"Failed to flag uncorrectable for {nu} errors!"
        assert ec == 0, f"Expected out_err_cnt=0 when uncorrectable, got {ec}"
        assert got == rx, f"Uncorrectable codeword corrupted received bytes (nu={nu})!"


@cocotb.test()
async def test_heavy_in_valid_bubbles_and_out_ready_backpressure(dut):
    """Sparse in_valid bubbles + heavy out_ready stalls on an 8-error codeword; check exact stability."""
    tb = RSTestbench(dut)
    await tb.reset()
    cw = rs_encode([(i * 13 + 7) & 0xFF for i in range(239)])
    rx = inject_errors(cw, {0: 0x11, 33: 0x22, 66: 0x33, 99: 0x44, 132: 0x55, 165: 0x66, 198: 0x77, 254: 0x88})
    got, ec, uc = await tb.decode_codeword(
        rx,
        in_valid_pat=[1, 0, 1, 1, 0],
        out_ready_pat=[0, 1, 0, 0, 1, 1, 0],
    )
    assert uc == 0 and ec == 8 and got == cw


@cocotb.test()
async def test_recovery_immediately_after_uncorrectable(dut):
    """An uncorrectable 11-error codeword followed immediately by an 8-error correctable codeword."""
    tb = RSTestbench(dut)
    await tb.reset()
    rng = random.Random(150303)
    cw1 = rs_encode([rng.randint(0, 255) for _ in range(239)])
    rx1 = inject_errors(cw1, {p: rng.randint(1, 255) for p in rng.sample(range(255), 11)})
    got1, ec1, uc1 = await tb.decode_codeword(rx1)
    assert uc1 == 1 and ec1 == 0 and got1 == rx1

    cw2 = rs_encode([rng.randint(0, 255) for _ in range(239)])
    rx2 = inject_errors(cw2, {p: rng.randint(1, 255) for p in rng.sample(range(255), 8)})
    got2, ec2, uc2 = await tb.decode_codeword(rx2)
    assert uc2 == 0 and ec2 == 8 and got2 == cw2


@cocotb.test()
async def test_mid_codeword_async_reset_recovery(dut):
    """Assert async reset mid-reception and confirm clean post-reset 8-error decode."""
    tb = RSTestbench(dut)
    await tb.reset()
    dut.in_valid.value = 1
    dut.in_data.value = 0x55
    for _ in range(50):
        await tb.step_cycle()

    dut.rst_n.value = 0
    tb.check_stability = False
    await tb.step_cycle()
    assert safe_int(dut.in_ready) == 0 and safe_int(dut.out_valid) == 0

    await tb.reset()
    cw = rs_encode([i & 0xFF for i in range(239)])
    rx = inject_errors(cw, {5: 0xAA, 50: 0x55, 150: 0xCC, 250: 0x33})
    got, ec, uc = await tb.decode_codeword(rx)
    assert uc == 0 and ec == 4 and got == cw
