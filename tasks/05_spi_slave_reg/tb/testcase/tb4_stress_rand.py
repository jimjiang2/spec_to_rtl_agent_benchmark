"""tb4_stress_rand: Constrained-random variable-length R/W bursts across all 4 modes & N_BYTES=1,2."""

import random
import cocotb
from common.tb_utils import get_seed
from spi_master_bfm import reset_all


@cocotb.test()
async def test_random_all_4_modes_n1_scoreboard(dut):
    """40 random variable-length bursts across all 4 (CPOL, CPHA) modes at N_BYTES=1 vs golden memory."""
    rng = random.Random(get_seed())
    masters = await reset_all(dut)
    keys = ["m0_n1", "m1_n1", "m2_n1", "m3_n1"]
    golden = {k: [0] * 256 for k in keys}

    for _ in range(40):
        k = rng.choice(keys)
        m = masters[k]
        addr = rng.randint(0, 255)
        length = rng.randint(1, 24)
        if rng.random() < 0.55:
            vals = [rng.randint(0, 255) for _ in range(length)]
            await m.write_burst(addr, vals)
            for i, v in enumerate(vals):
                golden[k][(addr + i) % 256] = v
        else:
            got = await m.read_burst(addr, length)
            exp = [golden[k][(addr + i) % 256] for i in range(length)]
            assert got == exp, f"{k} random read mismatch at addr={addr} len={length}"

    # Full 256-byte readback check on all 4 instances
    for k in keys:
        assert await masters[k].read_burst(0, 256) == golden[k], f"{k} final 256B dump mismatch"


@cocotb.test()
async def test_random_n2_scoreboard(dut):
    """30 random variable-length 16-bit bursts on Mode 0 & Mode 3 (N_BYTES=2) vs golden memory."""
    rng = random.Random(get_seed() + 55)
    masters = await reset_all(dut)
    keys = ["m0_n2", "m3_n2"]
    golden = {k: [0] * 256 for k in keys}

    for _ in range(30):
        k = rng.choice(keys)
        m = masters[k]
        addr = rng.randint(0, 255)
        length = rng.randint(1, 16)
        if rng.random() < 0.55:
            vals = [rng.randint(0, 0xFFFF) for _ in range(length)]
            await m.write_burst(addr, vals)
            for i, v in enumerate(vals):
                golden[k][(addr + i) % 256] = v
        else:
            got = await m.read_burst(addr, length)
            exp = [golden[k][(addr + i) % 256] for i in range(length)]
            assert got == exp, f"{k} random 16-bit read mismatch at addr={addr}"

    for k in keys:
        assert await masters[k].read_burst(0, 256) == golden[k], f"{k} final 256-word dump mismatch"
