"""tb4_stress_rand: 25 randomized RS(255,239) codewords mixing 0..8 errors, bursts, >8 uncorrectable, and stalls."""

import random
import cocotb
from rs_bfm import RSTestbench, inject_errors, rs_encode


@cocotb.test()
async def test_random_20_correctable_codewords(dut):
    """20 randomized RS(255,239) codewords with 0..8 random & burst errors and random backpressure."""
    tb = RSTestbench(dut)
    await tb.reset()
    rng = random.Random(202615)

    for idx in range(20):
        cw = rs_encode([rng.randint(0, 255) for _ in range(239)])
        nu = rng.choice([0, 1, 2, 3, 4, 5, 6, 7, 8, 8, 8])
        if nu > 0 and rng.random() < 0.35:
            # Contiguous burst
            start = rng.randint(0, 255 - nu)
            errs = {start + k: rng.randint(1, 255) for k in range(nu)}
        else:
            errs = {p: rng.randint(1, 255) for p in rng.sample(range(255), nu)}
        rx = inject_errors(cw, errs)
        or_pat = [1, 1, 0, 1] if (idx % 3 == 0) else None
        got, ec, uc = await tb.decode_codeword(rx, out_ready_pat=or_pat)
        assert uc == 0 and ec == nu and got == cw, f"Random codeword {idx} (nu={nu}) failed!"


@cocotb.test()
async def test_random_mixed_correctable_and_uncorrectable(dut):
    """Interleave 10 random codewords alternating 8-error correctable and 9..15-error uncorrectable."""
    tb = RSTestbench(dut)
    await tb.reset()
    rng = random.Random(202651)

    for idx in range(10):
        cw = rs_encode([rng.randint(0, 255) for _ in range(239)])
        if idx % 2 == 0:
            nu = rng.randint(9, 15)
            rx = inject_errors(cw, {p: rng.randint(1, 255) for p in rng.sample(range(255), nu)})
            got, ec, uc = await tb.decode_codeword(rx)
            assert uc == 1 and ec == 0 and got == rx, f"Uncorrectable iter {idx} (nu={nu}) failed!"
        else:
            nu = rng.randint(6, 8)
            rx = inject_errors(cw, {p: rng.randint(1, 255) for p in rng.sample(range(255), nu)})
            got, ec, uc = await tb.decode_codeword(rx)
            assert uc == 0 and ec == nu and got == cw, f"Correctable iter {idx} (nu={nu}) failed!"
