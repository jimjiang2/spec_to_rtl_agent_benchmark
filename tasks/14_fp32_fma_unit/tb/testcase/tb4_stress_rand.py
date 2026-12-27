"""tb4_stress_rand: 2000+ adversarial TestFloat-style boundary + random FP32 FMA vectors across all 5 rounding modes."""

import random
import cocotb
from fma_bfm import FMATestbench

BOUNDARY_POOL = [
    0x0000_0000, 0x8000_0000,             # ±0
    0x0000_0001, 0x8000_0001,             # ±min_subnormal
    0x0000_0002, 0x0000_0003,             # tiny subnormals
    0x0040_0000, 0x007F_FFFE, 0x007F_FFFF, 0x807F_FFFF,  # near max subnormal
    0x0080_0000, 0x8080_0000, 0x0080_0001,               # min normal
    0x3380_0000, 0x3400_0000, 0xB380_0000,               # 0.5 / 1.0 ulp of 1.0
    0x3F7F_FFFF, 0x3F80_0000, 0x3F80_0001,               # around +1.0
    0xBF7F_FFFF, 0xBF80_0000, 0xBF80_0001,               # around -1.0
    0x3F00_0000, 0x4000_0000, 0x4040_0000,               # 0.5, 2.0, 3.0
    0x5F80_0000, 0x6F80_0000,                            # large exponents
    0x7F7F_FFFE, 0x7F7F_FFFF, 0xFF7F_FFFF,               # ±MAX_FINITE
    0x7F80_0000, 0xFF80_0000,                            # ±Inf
    0x7FC0_0000, 0x7F80_0001, 0xFFC0_1234,               # qNaN, sNaN
]


@cocotb.test()
async def test_1000_adversarial_boundary_combinations(dut):
    """1,000 adversarial boundary triples (subnormals, ties, overflows, cancellations, NaNs) across all 5 RMs."""
    tb = FMATestbench(dut)
    await tb.reset()
    rng = random.Random(202614)
    vecs = []
    for _ in range(1000):
        a = rng.choice(BOUNDARY_POOL)
        b = rng.choice(BOUNDARY_POOL)
        c = rng.choice(BOUNDARY_POOL)
        rm = rng.randint(0, 4)
        vecs.append((a, b, c, rm))
    await tb.run_vectors(vecs, out_ready_pattern=[1, 1, 1, 0, 1, 1, 0, 1])


@cocotb.test()
async def test_1200_crafted_random_near_cancel_and_subnormal_sweep(dut):
    """1,200 crafted random vectors targeting close-exponent cancellations, subnormal boundaries, and full FP32 space."""
    tb = FMATestbench(dut)
    await tb.reset()
    rng = random.Random(202641)
    vecs = []

    def rand_fp(exp_lo: int, exp_hi: int) -> int:
        s = rng.randint(0, 1)
        e = rng.randint(exp_lo, exp_hi)
        f = rng.choice([0, 1, 2, 0x7FFFFE, 0x7FFFFF, rng.getrandbits(23), rng.getrandbits(23)])
        return (s << 31) | (e << 23) | f

    # 400 close-exponent near-cancellation vectors (ep ≈ ec!)
    for _ in range(400):
        ea = rng.randint(20, 220)
        eb = rng.randint(max(1, 127 - ea + 5), min(250, 370 - ea))
        a = (rng.randint(0, 1) << 31) | (ea << 23) | rng.getrandbits(23)
        b = (rng.randint(0, 1) << 31) | (eb << 23) | rng.getrandbits(23)
        ec = max(0, min(254, ea + eb - 127 + rng.randint(-3, 3)))
        c = (rng.randint(0, 1) << 31) | (ec << 23) | rng.getrandbits(23)
        vecs.append((a, b, c, rng.randint(0, 4)))

    # 400 subnormal-region vectors (product & addend around 2^-126 .. 2^-152)
    for _ in range(400):
        a = rand_fp(0, 20)
        b = rand_fp(100, 135)
        c = rand_fp(0, 3)
        vecs.append((a, b, c, rng.randint(0, 4)))

    # 400 wide-range random vectors
    for _ in range(400):
        vecs.append((rand_fp(0, 254), rand_fp(0, 254), rand_fp(0, 254), rng.randint(0, 4)))

    await tb.run_vectors(vecs, check_throughput=True)
