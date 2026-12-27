"""tb4_stress_rand: Randomized multi-mode 1/2/4-bit QSPI transactions and live-streaming bursts."""

import random
import cocotb
from spi_bfm import (
    DIR_FD,
    DIR_READ,
    DIR_WRITE,
    MODE_1BIT,
    MODE_2BIT,
    MODE_4BIT,
    MODE_SKIP,
    QSPITestbench,
)


@cocotb.test()
async def test_random_qspi_transactions(dut):
    """40 randomized 4-phase QSPI transactions across all modes, widths, CS lines, and dividers."""
    tb = QSPITestbench(dut)
    await tb.reset()
    rng = random.Random(202602)

    for idx in range(40):
        cpol = rng.randint(0, 1)
        cpha = rng.randint(0, 1)
        lsb = rng.randint(0, 1)
        cs_sel = rng.randint(0, 3)
        div = rng.choice([0, 1, 2, 3])
        cs_setup = rng.randint(0, 3)
        cs_hold = rng.randint(0, 3)

        cmd_mode = rng.choice([MODE_SKIP, MODE_1BIT, MODE_2BIT, MODE_4BIT])
        cmd = rng.randint(0, 255)
        addr_mode = rng.choice([MODE_SKIP, MODE_1BIT, MODE_2BIT, MODE_4BIT])
        addr_bytes = rng.randint(1, 4) if addr_mode != MODE_SKIP else 0
        addr = rng.getrandbits(32)
        dummy_cyc = rng.choice([0, 0, 2, 4, 6, 8])
        data_mode = rng.choice([MODE_SKIP, MODE_1BIT, MODE_2BIT, MODE_4BIT])
        if data_mode == MODE_1BIT:
            data_dir = rng.choice([DIR_WRITE, DIR_READ, DIR_FD])
        else:
            data_dir = rng.choice([DIR_WRITE, DIR_READ])
        data_len = rng.randint(1, 24) if data_mode != MODE_SKIP else 0

        tx = [rng.randint(0, 255) for _ in range(data_len)] if (data_mode and data_dir in (DIR_WRITE, DIR_FD)) else []
        slv = [rng.randint(0, 255) for _ in range(data_len)] if (data_mode and data_dir in (DIR_READ, DIR_FD)) else []

        got = await tb.run_transaction(
            cpol=cpol, cpha=cpha, lsb=lsb, cs_sel=cs_sel,
            div=div, cs_setup=cs_setup, cs_hold=cs_hold,
            cmd_mode=cmd_mode, cmd=cmd,
            addr_mode=addr_mode, addr_bytes=addr_bytes, addr=addr,
            dummy_cyc=dummy_cyc,
            data_mode=data_mode, data_dir=data_dir,
            tx_bytes=tx, slave_tx_bytes=slv, data_len=data_len,
        )

        if cmd_mode:
            assert tb.slave.rx_cmd == cmd, f"iter {idx}: cmd mismatch"
        if addr_mode and addr_bytes:
            exp_addr = [(addr >> (8 * (addr_bytes - 1 - k))) & 0xFF for k in range(addr_bytes)]
            assert tb.slave.rx_addr == exp_addr, f"iter {idx}: addr mismatch"
        assert tb.slave.dummy_count == dummy_cyc, f"iter {idx}: dummy mismatch"
        if data_mode and data_len:
            if data_dir in (DIR_WRITE, DIR_FD):
                assert tb.slave.rx_data == tx, f"iter {idx}: tx data mismatch"
            if data_dir in (DIR_READ, DIR_FD):
                assert got == slv, f"iter {idx}: rx data mismatch"


@cocotb.test()
async def test_random_long_streaming_bursts(dut):
    """6 long (32..64 byte) bursts in Write, Read, and 1-bit Full-Duplex forcing live SCLK clock-gating."""
    tb = QSPITestbench(dut)
    await tb.reset()
    rng = random.Random(202609)

    configs = [
        (MODE_4BIT, DIR_WRITE, 40, 0, 0),
        (MODE_4BIT, DIR_READ,  44, 0, 1),
        (MODE_2BIT, DIR_WRITE, 36, 1, 0),
        (MODE_2BIT, DIR_READ,  36, 1, 1),
        (MODE_1BIT, DIR_FD,    32, 0, 1),
        (MODE_4BIT, DIR_READ,  64, 1, 0),
    ]
    for mode, ddir, nbytes, cpol, cpha in configs:
        tx = [rng.randint(0, 255) for _ in range(nbytes)] if ddir in (DIR_WRITE, DIR_FD) else []
        slv = [rng.randint(0, 255) for _ in range(nbytes)] if ddir in (DIR_READ, DIR_FD) else []
        got = await tb.run_transaction(
            cpol=cpol, cpha=cpha, div=1,
            cmd_mode=MODE_1BIT, cmd=0xEC,
            addr_mode=mode, addr_bytes=3, addr=rng.getrandbits(24),
            dummy_cyc=4 if ddir == DIR_READ else 0,
            data_mode=mode, data_dir=ddir,
            tx_bytes=tx, slave_tx_bytes=slv, data_len=nbytes,
            stream_push_delay=2 if ddir in (DIR_WRITE, DIR_FD) else 0,
            stream_pop_delay=2 if ddir in (DIR_READ, DIR_FD) else 0,
        )
        if ddir in (DIR_WRITE, DIR_FD):
            assert tb.slave.rx_data == tx
        if ddir in (DIR_READ, DIR_FD):
            assert got == slv
