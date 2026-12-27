"""Single-coroutine CAN 2.0B Golden Codec, Peer Bus Node, and APB4 CSR Testbench for 11_can20b_ctrl."""

from cocotb.triggers import Timer
from cocotb.utils import get_sim_time
from common.tb_utils import safe_int

# Register Offsets
REG_CTRL        = 0x00
REG_BIT_DIV     = 0x04
REG_STATUS      = 0x08
REG_ERR_CNT     = 0x0C
REG_INT_EN      = 0x10
REG_INT_STAT    = 0x14
REG_FILTER_ID   = 0x18
REG_FILTER_MASK = 0x1C
REG_TX_ID       = 0x20
REG_TX_DLC      = 0x24
REG_TX_DATA0    = 0x28
REG_TX_DATA1    = 0x2C
REG_RX_ID       = 0x30
REG_RX_DLC      = 0x34
REG_RX_DATA0    = 0x38
REG_RX_DATA1    = 0x3C

CTRL_ENABLE      = 1 << 0
CTRL_LOOPBACK    = 1 << 1
CTRL_LISTEN_ONLY = 1 << 2
CTRL_ONE_SHOT    = 1 << 3
CTRL_TX_REQ      = 1 << 4
CTRL_RX_RELEASE  = 1 << 5

INT_TX_DONE  = 1 << 0
INT_RX_EVT   = 1 << 1
INT_ARB_LOST = 1 << 2
INT_ERR      = 1 << 3
INT_BUS_OFF  = 1 << 4


def can_crc15(bits: list[int]) -> int:
    crc = 0
    for b in bits:
        nxt = (b & 1) ^ ((crc >> 14) & 1)
        crc = ((crc << 1) & 0x7FFF) ^ (0x4599 if nxt else 0)
    return crc


def can_stuff(bits: list[int]) -> list[int]:
    out = []
    last = None
    run = 0
    for b in bits:
        out.append(b)
        if b == last:
            run += 1
        else:
            last = b
            run = 1
        if run == 5:
            sb = 1 - b
            out.append(sb)
            last = sb
            run = 1
    return out


def encode_can_frame(
    frame_id: int,
    data: list[int],
    ide: bool = False,
    rtr: bool = False,
    dlc: int | None = None,
    corrupt_crc: bool = False,
    inject_stuff_err_at: int | None = None,
) -> tuple[list[int], int]:
    """Encode a CAN 2.0B frame into wire bits (SOF .. CRC_DELIM) + return (stuffed_bits_through_crc, ack_slot_idx).

    Caller appends ACK_SLOT (1 for TX, 0 if ACKed), ACK_DELIM(1), EOF(7x1), IFS(3x1).
    """
    if dlc is None:
        dlc = len(data)
    nbytes = 0 if rtr else min(dlc, 8)
    raw = [0]  # SOF
    if not ide:
        for i in range(10, -1, -1):
            raw.append((frame_id >> i) & 1)
        raw.append(1 if rtr else 0)
        raw.append(0)  # IDE=0
        raw.append(0)  # r0=0
    else:
        for i in range(28, 17, -1):
            raw.append((frame_id >> i) & 1)
        raw.append(1)  # SRR=1
        raw.append(1)  # IDE=1
        for i in range(17, -1, -1):
            raw.append((frame_id >> i) & 1)
        raw.append(1 if rtr else 0)
        raw.append(0)  # r1=0
        raw.append(0)  # r0=0

    for i in range(3, -1, -1):
        raw.append((dlc >> i) & 1)

    for b_idx in range(nbytes):
        byte_v = data[b_idx] if b_idx < len(data) else 0
        for bit_i in range(7, -1, -1):
            raw.append((byte_v >> bit_i) & 1)

    crc = can_crc15(raw)
    if corrupt_crc:
        crc ^= 0x0001
    for i in range(14, -1, -1):
        raw.append((crc >> i) & 1)

    stuffed = can_stuff(raw)
    if inject_stuff_err_at is not None:
        # Force 6 consecutive zeros starting at inject_stuff_err_at
        idx = min(inject_stuff_err_at, max(1, len(stuffed) - 7))
        for k in range(6):
            stuffed[idx + k] = 0

    # Append CRC_DELIM (1)
    stuffed.append(1)
    ack_idx = len(stuffed)
    return stuffed, ack_idx


def decode_can_frame(wire_bits_through_crc: list[int]) -> dict:
    """Destuff wire bits (SOF .. CRC[0]), verify stuffing & CRC-15, and return decoded CAN 2.0B frame dict."""
    unstuffed = []
    last = None
    run = 0
    i = 0
    while i < len(wire_bits_through_crc):
        b = wire_bits_through_crc[i]
        unstuffed.append(b)
        if b == last:
            run += 1
        else:
            last = b
            run = 1
        i += 1
        if run == 5 and i < len(wire_bits_through_crc):
            sb = wire_bits_through_crc[i]
            assert sb == 1 - b, f"TX bit stuffing violation at wire bit {i}: 6 consecutive {b}s!"
            last = sb
            run = 1
            i += 1

    assert unstuffed[0] == 0, "SOF must be 0"
    pos = 1
    id_a = 0
    for _ in range(11):
        id_a = (id_a << 1) | unstuffed[pos]
        pos += 1
    rtr_srr = unstuffed[pos]; pos += 1
    ide = unstuffed[pos]; pos += 1
    if ide == 0:
        fid = id_a
        rtr = rtr_srr
        pos += 1  # r0
    else:
        assert rtr_srr == 1, "Extended frame SRR must be 1"
        id_b = 0
        for _ in range(18):
            id_b = (id_b << 1) | unstuffed[pos]
            pos += 1
        fid = (id_a << 18) | id_b
        rtr = unstuffed[pos]; pos += 1
        pos += 2  # r1, r0

    dlc = 0
    for _ in range(4):
        dlc = (dlc << 1) | unstuffed[pos]
        pos += 1
    nbytes = 0 if rtr else min(dlc, 8)
    data = []
    for _ in range(nbytes):
        val = 0
        for _ in range(8):
            val = (val << 1) | unstuffed[pos]
            pos += 1
        data.append(val)

    exp_crc = can_crc15(unstuffed[:pos])
    got_crc = 0
    for _ in range(15):
        got_crc = (got_crc << 1) | unstuffed[pos]
        pos += 1
    assert got_crc == exp_crc, f"TX CRC-15 mismatch: got 0x{got_crc:04X}, exp 0x{exp_crc:04X}"
    assert pos == len(unstuffed), f"Trailing unexpected bits: pos={pos}, len={len(unstuffed)}"
    return {"id": fid, "ide": bool(ide), "rtr": bool(rtr), "dlc": dlc, "data": data}


class CANTestbench:
    """Single-coroutine clock + APB4 driver + CAN peer node simulator."""

    def __init__(self, dut, bit_div: int = 7, half_ns: int = 5):
        self.dut = dut
        self.bit_div = bit_div
        self.bit_period = bit_div + 1
        self.sample_pt = (self.bit_period * 3) // 4
        self.half_ns = half_ns

    async def step_cycle(self) -> int:
        self.dut.clk.value = 0
        await Timer(self.half_ns, units="ns")
        prdata = safe_int(self.dut.prdata)
        self.dut.clk.value = 1
        await Timer(self.half_ns, units="ns")
        return prdata

    async def reset(self, cycles: int = 5):
        self.dut.psel.value = 0
        self.dut.penable.value = 0
        self.dut.pwrite.value = 0
        self.dut.paddr.value = 0
        self.dut.pwdata.value = 0
        self.dut.pstrb.value = 0
        self.dut.pprot.value = 0
        self.dut.peer_tx.value = 1
        self.dut.clk.value = 0
        self.dut.rst_n.value = 0
        await Timer(1, units="ns")
        for _ in range(cycles):
            await self.step_cycle()
        self.dut.rst_n.value = 1
        await Timer(1, units="ns")
        for _ in range(2):
            await self.step_cycle()

    async def apb_write(self, addr: int, data: int, strb: int = 0xF):
        self.dut.psel.value = 1
        self.dut.penable.value = 0
        self.dut.pwrite.value = 1
        self.dut.paddr.value = addr & 0xFF
        self.dut.pwdata.value = data & 0xFFFFFFFF
        self.dut.pstrb.value = strb & 0xF
        await self.step_cycle()
        self.dut.penable.value = 1
        await self.step_cycle()
        self.dut.psel.value = 0
        self.dut.penable.value = 0
        self.dut.pwrite.value = 0

    async def apb_read(self, addr: int) -> int:
        self.dut.psel.value = 1
        self.dut.penable.value = 0
        self.dut.pwrite.value = 0
        self.dut.paddr.value = addr & 0xFF
        await self.step_cycle()
        self.dut.penable.value = 1
        rdata = await self.step_cycle()
        self.dut.psel.value = 0
        self.dut.penable.value = 0
        return rdata

    async def load_tx_and_request(
        self,
        frame_id: int,
        data: list[int],
        ide: bool = False,
        rtr: bool = False,
        dlc: int | None = None,
        ctrl_flags: int = CTRL_ENABLE,
    ):
        if dlc is None:
            dlc = len(data)
        d0 = sum((data[i] & 0xFF) << (8 * i) for i in range(min(4, len(data))))
        d1 = sum((data[i] & 0xFF) << (8 * (i - 4)) for i in range(4, min(8, len(data))))
        id_reg = (frame_id & 0x1FFFFFFF) | ((1 << 29) if rtr else 0) | ((1 << 30) if ide else 0)
        await self.apb_write(REG_TX_ID, id_reg)
        await self.apb_write(REG_TX_DLC, dlc & 0xF)
        await self.apb_write(REG_TX_DATA0, d0)
        await self.apb_write(REG_TX_DATA1, d1)
        await self.apb_write(REG_CTRL, ctrl_flags | CTRL_TX_REQ)

    async def read_rx_frame(self) -> dict:
        id_r = await self.apb_read(REG_RX_ID)
        dlc_r = (await self.apb_read(REG_RX_DLC)) & 0xF
        d0 = await self.apb_read(REG_RX_DATA0)
        d1 = await self.apb_read(REG_RX_DATA1)
        ide = bool((id_r >> 30) & 1)
        rtr = bool((id_r >> 29) & 1)
        fid = id_r & (0x1FFFFFFF if ide else 0x7FF)
        nbytes = 0 if rtr else min(dlc_r, 8)
        all_b = [(d0 >> (8 * i)) & 0xFF for i in range(4)] + [(d1 >> (8 * i)) & 0xFF for i in range(4)]
        return {"id": fid, "ide": ide, "rtr": rtr, "dlc": dlc_r, "data": all_b[:nbytes]}

    async def capture_dut_tx(
        self,
        send_ack: bool = True,
        max_wait_cycles: int = 500,
    ) -> dict:
        """Wait for DUT SOF on dut_tx, capture full stuffed CAN frame, optionally ACK it, and decode/verify CRC."""
        self.dut.peer_tx.value = 1
        # Wait for SOF (dut_tx == 0)
        found = False
        for _ in range(max_wait_cycles):
            if safe_int(self.dut.dut_tx) == 0:
                found = True
                break
            await self.step_cycle()
        assert found, "Timed out waiting for DUT SOF on can_tx"

        # Now at cycle 0 of SOF! Capture bit-by-bit by decoding dynamically until CRC_DELIM.
        bits = []
        raw_unstuffed = []
        last = None
        run = 0
        total_unstuffed_needed = None

        for _ in range(160):
            # Advance to sample point of current bit
            for _ in range(self.sample_pt):
                await self.step_cycle()
            b = safe_int(self.dut.dut_tx)
            bits.append(b)
            # Advance to end of bit
            for _ in range(self.bit_period - self.sample_pt):
                await self.step_cycle()

            # Incremental destuffing to know exact end of CRC-15
            if run == 5:
                assert b == 1 - last, f"DUT stuff violation: 6 consecutive {last}s"
                last = b
                run = 1
            else:
                raw_unstuffed.append(b)
                if b == last:
                    run += 1
                else:
                    last = b
                    run = 1
                # Determine total unstuffed length once DLC is decoded
                if total_unstuffed_needed is None and len(raw_unstuffed) >= 19:
                    ide = raw_unstuffed[13]
                    if ide == 0:
                        rtr = raw_unstuffed[12]
                        dlc = (raw_unstuffed[15] << 3) | (raw_unstuffed[16] << 2) | (raw_unstuffed[17] << 1) | raw_unstuffed[18]
                        nbytes = 0 if rtr else min(dlc, 8)
                        total_unstuffed_needed = 19 + nbytes * 8 + 15
                    elif len(raw_unstuffed) >= 39:
                        rtr = raw_unstuffed[32]
                        dlc = (raw_unstuffed[35] << 3) | (raw_unstuffed[36] << 2) | (raw_unstuffed[37] << 1) | raw_unstuffed[38]
                        nbytes = 0 if rtr else min(dlc, 8)
                        total_unstuffed_needed = 39 + nbytes * 8 + 15

            if total_unstuffed_needed is not None and len(raw_unstuffed) == total_unstuffed_needed:
                # If last 5 CRC bits were identical, consume the 1 trailing stuff bit before CRC_DELIM!
                if run == 5:
                    for _ in range(self.sample_pt):
                        await self.step_cycle()
                    sb = safe_int(self.dut.dut_tx)
                    assert sb == 1 - last, f"DUT missing trailing CRC stuff bit: expected {1 - last}, got {sb}"
                    bits.append(sb)
                    for _ in range(self.bit_period - self.sample_pt):
                        await self.step_cycle()
                break

        assert total_unstuffed_needed is not None, "Failed to decode DUT TX frame header"
        decoded = decode_can_frame(bits)

        # CRC_DELIM (1 bit, must be 1)
        for _ in range(self.sample_pt):
            await self.step_cycle()
        assert safe_int(self.dut.dut_tx) == 1, "CRC delimiter must be recessive 1"
        for _ in range(self.bit_period - self.sample_pt):
            await self.step_cycle()

        # ACK_SLOT (1 bit: peer drives 0 if send_ack else 1)
        self.dut.peer_tx.value = 0 if send_ack else 1
        for _ in range(self.bit_period):
            await self.step_cycle()
        self.dut.peer_tx.value = 1

        if send_ack:
            # ACK_DELIM(1) + EOF(7) + IFS(3) = 11 bit-times
            for _ in range(11 * self.bit_period):
                await self.step_cycle()
        else:
            # Wait through error flag + delimiter + IFS (~18 bit-times)
            for _ in range(20 * self.bit_period):
                await self.step_cycle()

        return decoded

    async def peer_send_frame(
        self,
        frame_id: int,
        data: list[int],
        ide: bool = False,
        rtr: bool = False,
        dlc: int | None = None,
        corrupt_crc: bool = False,
        inject_stuff_err_at: int | None = None,
    ) -> tuple[bool, bool]:
        """Peer transmits a CAN 2.0B frame onto peer_tx. Returns (dut_acked, saw_active_error_flag)."""
        bits_through_delim, _ = encode_can_frame(
            frame_id, data, ide=ide, rtr=rtr, dlc=dlc,
            corrupt_crc=corrupt_crc, inject_stuff_err_at=inject_stuff_err_at,
        )
        saw_err_flag = False
        dom_run = 0
        print(f"DBG-PEERSTART t={get_sim_time()} len={len(bits_through_delim)} b0={bits_through_delim[0]}")

        for b in bits_through_delim:
            self.dut.peer_tx.value = b
            print(f"DBG-PEERBIT t={get_sim_time()} bit={b}")
            for c in range(self.bit_period):
                await self.step_cycle()
                if c == self.sample_pt:
                    if safe_int(self.dut.dut_tx) == 0:
                        dom_run += 1
                        if dom_run >= 6:
                            saw_err_flag = True
                    else:
                        dom_run = 0
            if inject_stuff_err_at is not None and saw_err_flag:
                # Real CAN peer aborts remaining frame bits immediately on Error Flag
                break

        # ACK_SLOT: peer releases to 1 and checks if DUT drives dominant 0!
        self.dut.peer_tx.value = 1
        dut_acked = False
        for c in range(self.bit_period):
            await self.step_cycle()
            if c == self.sample_pt:
                if safe_int(self.dut.dut_tx) == 0:
                    dut_acked = True
                    dom_run += 1
                    if dom_run >= 6:
                        saw_err_flag = True
                else:
                    dom_run = 0

        # ACK_DELIM(1) + EOF(7) + IFS(3) (+ extra if error flag was raised)
        tail_bits = 18 if (corrupt_crc or inject_stuff_err_at is not None) else 11
        for _ in range(tail_bits):
            for c in range(self.bit_period):
                await self.step_cycle()
                if c == self.sample_pt:
                    if safe_int(self.dut.dut_tx) == 0:
                        dom_run += 1
                        if dom_run >= 6:
                            saw_err_flag = True
                    else:
                        dom_run = 0

        return dut_acked, saw_err_flag
