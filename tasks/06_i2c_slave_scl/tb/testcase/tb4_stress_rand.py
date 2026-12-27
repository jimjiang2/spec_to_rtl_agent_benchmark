"""tb4_stress_rand: Constrained-random burst W/R, Repeated START, current-addr R, wrong-ID probes."""

import random
import cocotb
from common.tb_utils import get_seed
from i2c_master_bfm import SLAVE_ID, reset_slave


@cocotb.test()
async def test_random_mixed_i2c_scoreboard(dut):
    """50 randomized transactions (burst writes, Sr reads, current-addr reads, wrong-ID probes) vs golden 256B."""
    rng = random.Random(get_seed())
    m = await reset_slave(dut)
    golden = [0] * 256
    ptr = 0

    for step in range(50):
        op = rng.choice(["write", "sr_read", "cur_read", "wrong_id"])
        if op == "write":
            addr = rng.randint(0, 255)
            n = rng.randint(1, 12)
            vals = [rng.randint(0, 255) for _ in range(n)]
            assert await m.write_regs(SLAVE_ID, addr, vals), f"step {step} write NACKed"
            for i, v in enumerate(vals):
                golden[(addr + i) % 256] = v
            ptr = (addr + n) % 256

        elif op == "sr_read":
            addr = rng.randint(0, 255)
            n = rng.randint(1, 12)
            got = await m.read_regs_sr(SLAVE_ID, addr, n)
            exp = [golden[(addr + i) % 256] for i in range(n)]
            assert got == exp, f"step {step} sr_read mismatch at 0x{addr:02X}"
            ptr = (addr + n) % 256

        elif op == "cur_read":
            n = rng.randint(1, 8)
            got = await m.read_regs_current(SLAVE_ID, n)
            exp = [golden[(ptr + i) % 256] for i in range(n)]
            assert got == exp, f"step {step} cur_read mismatch at ptr=0x{ptr:02X}"
            ptr = (ptr + n) % 256

        else:
            bad_id = rng.choice([0x12, 0x34, 0x51, 0x6E])
            assert not await m.write_regs(bad_id, rng.randint(0, 255), [0xAA])

    assert await m.read_regs_sr(SLAVE_ID, 0x00, 256) == golden


@cocotb.test()
async def test_random_chained_sr_stress(dut):
    """12 chained Repeated START write/read operations within a single STOP-less bus session."""
    rng = random.Random(get_seed() + 77)
    m = await reset_slave(dut)
    golden = [0] * 256

    await m.start()
    for i in range(12):
        if i > 0:
            await m.rep_start()
        addr = rng.randint(0, 250)
        n = rng.randint(1, 5)
        vals = [rng.randint(0, 255) for _ in range(n)]
        assert await m.write_byte((SLAVE_ID << 1) | 0)
        assert await m.write_byte(addr)
        for v in vals:
            assert await m.write_byte(v)
        for k, v in enumerate(vals):
            golden[(addr + k) % 256] = v

        # Immediately Sr -> set ptr -> Sr -> read back
        await m.rep_start()
        assert await m.write_byte((SLAVE_ID << 1) | 0)
        assert await m.write_byte(addr)
        await m.rep_start()
        assert await m.write_byte((SLAVE_ID << 1) | 1)
        got = [await m.read_byte(send_ack=(k < n - 1)) for k in range(n)]
        assert got == vals, f"chained Sr[{i}] mismatch: got={got}, exp={vals}"

    await m.stop()
    assert await m.read_regs_sr(SLAVE_ID, 0x00, 256) == golden
