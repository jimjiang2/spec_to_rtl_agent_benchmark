"""Single-coroutine 4-Bank Open-Page DDR/SDRAM Model + Cycle-Exact JEDEC Timing Checker + Host Driver."""

from collections import deque
from cocotb.triggers import Timer
from common.tb_utils import safe_int

CMD_NOP = 0
CMD_ACT = 1
CMD_RD  = 2
CMD_WR  = 3
CMD_PRE = 4
CMD_REF = 5

T_RCD  = 3
T_RP   = 3
T_RAS  = 7
T_CAS  = 3
T_WR   = 3
T_WTR  = 2
T_RTW  = 4
T_RFC  = 8
T_REFI = 128


def make_addr(row: int, bank: int, col: int) -> int:
    return ((row & 0xFF) << 10) | ((bank & 0x3) << 8) | (col & 0xFF)


class DDRTestbench:
    """Single-coroutine Host Driver + 4-Bank SDRAM Memory Model + Strict JEDEC Timing Verifier."""

    def __init__(self, dut, half_ns: int = 5):
        self.dut = dut
        self.half_ns = half_ns
        self.mem: dict[int, int] = {}
        self.req_q = deque()        # (req_id, req_write, req_addr, req_wdata, req_wstrb)
        self.rsp_log = []           # (cycle, rsp_id, rsp_write, rsp_rdata)
        self.rsp_ready_val = 1
        self.rsp_ready_prob = 1.0
        self.rng = None
        self.check_enabled = True
        self.reset_tracking()

    def reset_tracking(self):
        self.cycle = 0
        self.bank_open = [False] * 4
        self.bank_row = [0] * 4
        self.last_act = [-1000] * 4
        self.last_pre = [-1000] * 4
        self.last_wr_bank = [-1000] * 4
        self.last_wr_any = -1000
        self.last_rd_any = -1000
        self.last_ref = -1000
        self.rd_pipe = deque()      # (due_cycle, rdata)
        self.cmd_counts = {c: 0 for c in range(6)}
        self.cmd_log = []           # (cycle, cmd, bank, row, col, pre_all)
        self.ref_cycles = []
        self.timing_errors: list[str] = []
        self.rsp_stability_errors: list[str] = []
        self._prev_rsp_stalled = None

    def enqueue_write(self, req_id: int, row: int, bank: int, col: int, data: int, strb: int = 0xF):
        self.req_q.append((req_id & 0xF, 1, make_addr(row, bank, col), data & 0xFFFFFFFF, strb & 0xF))

    def enqueue_read(self, req_id: int, row: int, bank: int, col: int):
        self.req_q.append((req_id & 0xF, 0, make_addr(row, bank, col), 0, 0xF))

    def _check_and_exec_ddr(self, cmd: int, bank: int, row: int, col: int, pre_all: int, wdata: int, wstrb: int):
        t = self.cycle
        if cmd != CMD_NOP:
            self.cmd_counts[cmd] = self.cmd_counts.get(cmd, 0) + 1
            self.cmd_log.append((t, cmd, bank, row, col, pre_all))

        if not self.check_enabled or cmd == CMD_NOP:
            return

        if cmd == CMD_ACT:
            if self.bank_open[bank]:
                self.timing_errors.append(f"t={t}: ACT bank {bank} while already open (row {self.bank_row[bank]})")
            if t - self.last_pre[bank] < T_RP:
                self.timing_errors.append(f"t={t}: tRP violated bank {bank} ({t - self.last_pre[bank]} < {T_RP})")
            if t - self.last_ref < T_RFC:
                self.timing_errors.append(f"t={t}: tRFC violated before ACT ({t - self.last_ref} < {T_RFC})")
            self.bank_open[bank] = True
            self.bank_row[bank] = row
            self.last_act[bank] = t

        elif cmd == CMD_PRE:
            if pre_all:
                for b in range(4):
                    if self.bank_open[b]:
                        if t - self.last_act[b] < T_RAS:
                            self.timing_errors.append(f"t={t}: tRAS violated PRE_ALL bank {b} ({t - self.last_act[b]} < {T_RAS})")
                        if t - self.last_wr_bank[b] < T_WR:
                            self.timing_errors.append(f"t={t}: tWR violated PRE_ALL bank {b} ({t - self.last_wr_bank[b]} < {T_WR})")
                        self.bank_open[b] = False
                        self.last_pre[b] = t
            else:
                if self.bank_open[bank]:
                    if t - self.last_act[bank] < T_RAS:
                        self.timing_errors.append(f"t={t}: tRAS violated bank {bank} ({t - self.last_act[bank]} < {T_RAS})")
                    if t - self.last_wr_bank[bank] < T_WR:
                        self.timing_errors.append(f"t={t}: tWR violated bank {bank} ({t - self.last_wr_bank[bank]} < {T_WR})")
                    self.bank_open[bank] = False
                    self.last_pre[bank] = t

        elif cmd == CMD_RD:
            if not self.bank_open[bank]:
                self.timing_errors.append(f"t={t}: RD on closed bank {bank}")
            if t - self.last_act[bank] < T_RCD:
                self.timing_errors.append(f"t={t}: tRCD violated RD bank {bank} ({t - self.last_act[bank]} < {T_RCD})")
            if t - self.last_wr_any < T_WTR:
                self.timing_errors.append(f"t={t}: tWTR violated RD ({t - self.last_wr_any} < {T_WTR})")
            self.last_rd_any = t
            addr = make_addr(self.bank_row[bank], bank, col)
            val = self.mem.get(addr, 0)
            self.rd_pipe.append((t + T_CAS, val))

        elif cmd == CMD_WR:
            if not self.bank_open[bank]:
                self.timing_errors.append(f"t={t}: WR on closed bank {bank}")
            if t - self.last_act[bank] < T_RCD:
                self.timing_errors.append(f"t={t}: tRCD violated WR bank {bank} ({t - self.last_act[bank]} < {T_RCD})")
            if t - self.last_rd_any < T_RTW:
                self.timing_errors.append(f"t={t}: tRTW violated WR ({t - self.last_rd_any} < {T_RTW})")
            self.last_wr_bank[bank] = t
            self.last_wr_any = t
            addr = make_addr(self.bank_row[bank], bank, col)
            old = self.mem.get(addr, 0)
            new = old
            for byte_i in range(4):
                if (wstrb >> byte_i) & 1:
                    m = 0xFF << (8 * byte_i)
                    new = (new & ~m) | (wdata & m)
            self.mem[addr] = new

        elif cmd == CMD_REF:
            if any(self.bank_open):
                self.timing_errors.append(f"t={t}: REF issued while banks still open: {self.bank_open}")
            for b in range(4):
                if t - self.last_pre[b] < T_RP:
                    self.timing_errors.append(f"t={t}: tRP violated before REF bank {b} ({t - self.last_pre[b]} < {T_RP})")
            if t - self.last_ref < T_RFC:
                self.timing_errors.append(f"t={t}: tRFC violated back-to-back REF ({t - self.last_ref} < {T_RFC})")
            self.last_ref = t
            self.ref_cycles.append(t)

        else:
            self.timing_errors.append(f"t={t}: Illegal ddr_cmd={cmd}")

    async def step_cycle(self):
        # Drive host req and SDRAM read return before clk posedge
        if self.req_q:
            rid, rwr, raddr, rwdata, rwstrb = self.req_q[0]
            self.dut.req_valid.value = 1
            self.dut.req_id.value = rid
            self.dut.req_write.value = rwr
            self.dut.req_addr.value = raddr
            self.dut.req_wdata.value = rwdata
            self.dut.req_wstrb.value = rwstrb
            req_v = 1
        else:
            self.dut.req_valid.value = 0
            req_v = 0

        self.dut.rsp_ready.value = self.rsp_ready_val
        rsp_rdy = self.rsp_ready_val

        # Drive ddr_rvalid / ddr_rdata if due at self.cycle
        if self.rd_pipe and self.rd_pipe[0][0] == self.cycle:
            _, rv = self.rd_pipe.popleft()
            self.dut.ddr_rvalid.value = 1
            self.dut.ddr_rdata.value = rv
        else:
            self.dut.ddr_rvalid.value = 0
            self.dut.ddr_rdata.value = 0

        self.dut.clk.value = 0
        await Timer(self.half_ns, units="ns")

        # Sample DUT outputs just before posedge clk
        req_rdy = safe_int(self.dut.req_ready)
        rsp_v = safe_int(self.dut.rsp_valid)
        rsp_id = safe_int(self.dut.rsp_id) if rsp_v else 0
        rsp_wr = safe_int(self.dut.rsp_write) if rsp_v else 0
        rsp_rd = safe_int(self.dut.rsp_rdata) if rsp_v else 0

        cmd = safe_int(self.dut.ddr_cmd)
        bank = safe_int(self.dut.ddr_bank)
        row = safe_int(self.dut.ddr_row)
        col = safe_int(self.dut.ddr_col)
        pre_all = safe_int(self.dut.ddr_pre_all)
        wdata = safe_int(self.dut.ddr_wdata)
        wstrb = safe_int(self.dut.ddr_wstrb)

        # Check rsp stability under backpressure
        if self.check_enabled:
            if self._prev_rsp_stalled is not None:
                if not rsp_v or (rsp_id, rsp_wr, rsp_rd) != self._prev_rsp_stalled:
                    self.rsp_stability_errors.append(
                        f"t={self.cycle}: rsp changed while rsp_valid && !rsp_ready!"
                    )
            if rsp_v and not rsp_rdy:
                self._prev_rsp_stalled = (rsp_id, rsp_wr, rsp_rd)
            else:
                self._prev_rsp_stalled = None

        self.dut.clk.value = 1
        await Timer(self.half_ns, units="ns")

        # Execute SDRAM command latched on this posedge
        self._check_and_exec_ddr(cmd, bank, row, col, pre_all, wdata, wstrb)

        if req_v and req_rdy:
            self.req_q.popleft()
        if rsp_v and rsp_rdy:
            self.rsp_log.append((self.cycle, rsp_id, rsp_wr, rsp_rd))

        if self.rng is not None:
            self.rsp_ready_val = 1 if self.rng.random() <= self.rsp_ready_prob else 0

        self.cycle += 1

    async def reset(self, cycles: int = 5):
        self.req_q.clear()
        self.rsp_log.clear()
        self.mem.clear()
        self.rsp_ready_val = 1
        self.rng = None
        self.reset_tracking()
        self.check_enabled = False
        self.dut.rst_n.value = 0
        self.dut.req_valid.value = 0
        self.dut.rsp_ready.value = 1
        self.dut.ddr_rvalid.value = 0
        self.dut.ddr_rdata.value = 0
        await Timer(1, units="ns")
        for _ in range(cycles):
            await self.step_cycle()
        self.dut.rst_n.value = 1
        await Timer(1, units="ns")
        self.reset_tracking()
        self.check_enabled = True
        for _ in range(2):
            await self.step_cycle()

    async def wait_responses(self, target_count: int, max_cycles: int = 2000):
        for _ in range(max_cycles):
            if len(self.rsp_log) >= target_count:
                return
            await self.step_cycle()
        raise AssertionError(f"Timed out waiting for {target_count} responses (got {len(self.rsp_log)})")

    def assert_clean(self):
        assert not self.timing_errors, f"JEDEC timing violations: {self.timing_errors[:5]}"
        assert not self.rsp_stability_errors, f"Response stability errors: {self.rsp_stability_errors[:5]}"
