"""tb4_stress_rand: Constrained-random mixed-speed (400kHz..3MHz) scoreboard & 3MHz chained Sr stress."""

import random
import cocotb
from cocotb.triggers import Timer
from common.tb_utils import get_seed
from i2c_sync_bfm import SLAVE_ID, setup_sync_slave


@cocotb.test()
async def test_random_mixed_speed_i2c_scoreboard(dut):
    """50 randomized transactions across 400kHz/1MHz/2MHz/3MHz with random async phase jitter vs golden 256B."""
    rng = random.Random(get_seed())
    m = await setup_sync_slave(dut, freq_key="3MHz")
    golden = [0] * 256
    ptr = 0

    for step in range(50):
        # Mix bus frequencies heavily weighted toward 3MHz & 2MHz
        m.set_freq(rng.choice(["400kHz", "1MHz", "2MHz", "3MHz", "3MHz", "3MHz"]))
        # Inject random sub-cycle phase jitter relative to 36 MHz clk
        await Timer(rng.randint(1_000, 35_000), units="ps")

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

    m.set_freq("3MHz")
    assert await m.read_regs_sr(SLAVE_ID, 0x00, 256) == golden
    await Timer(5_000, units="ps")


@cocotb.test()
async def test_random_3mhz_chained_sr_stress(dut):
    """12 chained Repeated START write/read operations at 3 MHz SCL within a single STOP-less session."""
    rng = random.Random(get_seed() + 88)
    m = await setup_sync_slave(dut, freq_key="3MHz")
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

        await m.rep_start()
        assert await m.write_byte((SLAVE_ID << 1) | 0)
        assert await m.write_byte(addr)
        await m.rep_start()
        assert await m.write_byte((SLAVE_ID << 1) | 1)
        got = [await m.read_byte(send_ack=(k < n - 1)) for k in range(n)]
        assert got == vals, f"3MHz chained Sr[{i}] mismatch: got={got}, exp={vals}"

    await m.stop()
    assert await m.read_regs_sr(SLAVE_ID, 0x00, 256) == golden
    await Timer(5_000, units="ps")
