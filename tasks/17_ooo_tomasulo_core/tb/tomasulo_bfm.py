"""Single-coroutine Out-of-Order Tomasulo Core Testbench, Memory Model & Golden ISA Simulator."""

from collections import deque
from dataclasses import dataclass
from cocotb.triggers import Timer
from common.tb_utils import safe_int

OP_ADD  = 0
OP_SUB  = 1
OP_XOR  = 2
OP_ADDI = 3
OP_MUL  = 4
OP_DIVU = 5
OP_LD   = 6
OP_ST   = 7
OP_BEQ  = 8
OP_BNE  = 9


@dataclass
class Uop:
    op: int
    pc: int
    rd: int = 0
    rs1: int = 0
    rs2: int = 0
    imm: int = 0
    strb: int = 0xF
    pred_taken: int = 0


def u_add(pc, rd, rs1, rs2): return Uop(OP_ADD, pc, rd=rd, rs1=rs1, rs2=rs2)
def u_sub(pc, rd, rs1, rs2): return Uop(OP_SUB, pc, rd=rd, rs1=rs1, rs2=rs2)
def u_xor(pc, rd, rs1, rs2): return Uop(OP_XOR, pc, rd=rd, rs1=rs1, rs2=rs2)
def u_addi(pc, rd, rs1, imm): return Uop(OP_ADDI, pc, rd=rd, rs1=rs1, imm=imm & 0xFFFFFFFF)
def u_mul(pc, rd, rs1, rs2): return Uop(OP_MUL, pc, rd=rd, rs1=rs1, rs2=rs2)
def u_divu(pc, rd, rs1, rs2): return Uop(OP_DIVU, pc, rd=rd, rs1=rs1, rs2=rs2)
def u_ld(pc, rd, rs1, imm=0): return Uop(OP_LD, pc, rd=rd, rs1=rs1, imm=imm & 0xFFFFFFFF)
def u_st(pc, rs1, rs2, imm=0, strb=0xF): return Uop(OP_ST, pc, rs1=rs1, rs2=rs2, imm=imm & 0xFFFFFFFF, strb=strb)
def u_beq(pc, rs1, rs2, target, pred_taken=0): return Uop(OP_BEQ, pc, rs1=rs1, rs2=rs2, imm=target & 0xFFFFFFFF, pred_taken=pred_taken)
def u_bne(pc, rs1, rs2, target, pred_taken=0): return Uop(OP_BNE, pc, rs1=rs1, rs2=rs2, imm=target & 0xFFFFFFFF, pred_taken=pred_taken)


def golden_run_program(prog: dict[int, Uop], start_pc: int, init_mem: dict[int, int], max_steps: int = 500):
    """Exact in-order architectural reference simulator returning (commit_list, final_regs, final_mem)."""
    regs = [0] * 16
    mem = dict(init_mem)
    commits = []
    pc = start_pc

    for _ in range(max_steps):
        if pc not in prog:
            break
        u = prog[pc]
        v1 = regs[u.rs1] & 0xFFFFFFFF
        v2 = regs[u.rs2] & 0xFFFFFFFF
        we = 0
        rd = 0
        wd = 0
        nxt_pc = (pc + 4) & 0xFFFFFFFF

        if u.op == OP_ADD:
            res = (v1 + v2) & 0xFFFFFFFF
            we, rd, wd = (1, u.rd, res) if u.rd != 0 else (0, 0, 0)
        elif u.op == OP_SUB:
            res = (v1 - v2) & 0xFFFFFFFF
            we, rd, wd = (1, u.rd, res) if u.rd != 0 else (0, 0, 0)
        elif u.op == OP_XOR:
            res = (v1 ^ v2) & 0xFFFFFFFF
            we, rd, wd = (1, u.rd, res) if u.rd != 0 else (0, 0, 0)
        elif u.op == OP_ADDI:
            res = (v1 + u.imm) & 0xFFFFFFFF
            we, rd, wd = (1, u.rd, res) if u.rd != 0 else (0, 0, 0)
        elif u.op == OP_MUL:
            res = (v1 * v2) & 0xFFFFFFFF
            we, rd, wd = (1, u.rd, res) if u.rd != 0 else (0, 0, 0)
        elif u.op == OP_DIVU:
            res = 0xFFFFFFFF if v2 == 0 else (v1 // v2)
            we, rd, wd = (1, u.rd, res) if u.rd != 0 else (0, 0, 0)
        elif u.op == OP_LD:
            addr = (v1 + u.imm) & 0xFFFFFFFC
            res = mem.get(addr, 0) & 0xFFFFFFFF
            we, rd, wd = (1, u.rd, res) if u.rd != 0 else (0, 0, 0)
        elif u.op == OP_ST:
            addr = (v1 + u.imm) & 0xFFFFFFFC
            old = mem.get(addr, 0)
            new = old
            for b in range(4):
                if (u.strb >> b) & 1:
                    m = 0xFF << (8 * b)
                    new = (new & ~m) | (v2 & m)
            mem[addr] = new
        elif u.op == OP_BEQ:
            if v1 == v2:
                nxt_pc = u.imm
        elif u.op == OP_BNE:
            if v1 != v2:
                nxt_pc = u.imm

        if we:
            regs[rd] = wd
        commits.append((pc, we, rd, wd))
        pc = nxt_pc

    return commits, regs, mem


class TomasuloTestbench:
    """Single-coroutine Fetch/Dispatch Driver + Variable-Latency Memory + Trace Checker."""

    def __init__(self, dut, half_ns: int = 5):
        self.dut = dut
        self.half_ns = half_ns
        self.mem: dict[int, int] = {}
        self.rd_latency = 2
        self.mem_rd_ready_prob = 1.0
        self.mem_wr_ready_prob = 1.0
        self.rng = None
        self.reset_state()

    def reset_state(self):
        self.cycle = 0
        self.rd_pipe = deque()      # (due_cycle, rdata)
        self.commits = []           # (cycle, pc, we, rd, wdata)
        self.cdb_log = []           # (cycle, pc)
        self.mispredicts = []       # (cycle, redirect_pc)
        self.mem_rd_log = []        # (cycle, addr)
        self.mem_wr_log = []        # (cycle, addr, wdata, wstrb)
        self.rd_rdy = 1
        self.wr_rdy = 1

    async def step_cycle(self, fetch_uop: Uop | None = None):
        if fetch_uop is not None:
            self.dut.disp_valid.value = 1
            self.dut.disp_op.value = fetch_uop.op
            self.dut.disp_pc.value = fetch_uop.pc
            self.dut.disp_rd.value = fetch_uop.rd
            self.dut.disp_rs1.value = fetch_uop.rs1
            self.dut.disp_rs2.value = fetch_uop.rs2
            self.dut.disp_imm.value = fetch_uop.imm
            self.dut.disp_strb.value = fetch_uop.strb
            self.dut.disp_pred_taken.value = fetch_uop.pred_taken
            dv = 1
        else:
            self.dut.disp_valid.value = 0
            dv = 0

        rd_rdy = self.rd_rdy
        wr_rdy = self.wr_rdy
        self.dut.mem_rd_ready.value = rd_rdy
        self.dut.mem_wr_ready.value = wr_rdy

        if self.rd_pipe and self.rd_pipe[0][0] <= self.cycle:
            _, rdat = self.rd_pipe.popleft()
            self.dut.mem_rd_rvalid.value = 1
            self.dut.mem_rd_rdata.value = rdat
        else:
            self.dut.mem_rd_rvalid.value = 0
            self.dut.mem_rd_rdata.value = 0

        self.dut.clk.value = 0
        await Timer(self.half_ns, units="ns")

        d_rdy = safe_int(self.dut.disp_ready)
        mrd_v = safe_int(self.dut.mem_rd_valid)
        mrd_a = safe_int(self.dut.mem_rd_addr) if mrd_v else 0
        mwr_v = safe_int(self.dut.mem_wr_valid)
        mwr_a = safe_int(self.dut.mem_wr_addr) if mwr_v else 0
        mwr_d = safe_int(self.dut.mem_wr_wdata) if mwr_v else 0
        mwr_s = safe_int(self.dut.mem_wr_wstrb) if mwr_v else 0

        c_v = safe_int(self.dut.commit_valid)
        c_pc = safe_int(self.dut.commit_pc) if c_v else 0
        c_we = safe_int(self.dut.commit_we) if c_v else 0
        c_rd = safe_int(self.dut.commit_rd) if c_v else 0
        c_wd = safe_int(self.dut.commit_wdata) if c_v else 0

        bm_v = safe_int(self.dut.br_mispredict)
        bm_pc = safe_int(self.dut.br_redirect_pc) if bm_v else 0

        cdb_v = safe_int(self.dut.cdb_valid)
        cdb_pc = safe_int(self.dut.cdb_pc) if cdb_v else 0

        self.dut.clk.value = 1
        await Timer(self.half_ns, units="ns")
        self.cycle += 1

        if mrd_v and rd_rdy:
            wa = mrd_a & 0xFFFFFFFC
            self.mem_rd_log.append((self.cycle, wa))
            self.rd_pipe.append((self.cycle + max(1, self.rd_latency), self.mem.get(wa, 0)))

        if mwr_v and wr_rdy:
            wa = mwr_a & 0xFFFFFFFC
            self.mem_wr_log.append((self.cycle, wa, mwr_d, mwr_s))
            old = self.mem.get(wa, 0)
            new = old
            for b in range(4):
                if (mwr_s >> b) & 1:
                    m = 0xFF << (8 * b)
                    new = (new & ~m) | (mwr_d & m)
            self.mem[wa] = new

        if c_v:
            self.commits.append((self.cycle, c_pc, c_we, c_rd, c_wd))
        if cdb_v:
            self.cdb_log.append((self.cycle, cdb_pc))
        if bm_v:
            self.mispredicts.append((self.cycle, bm_pc))

        if self.rng is not None:
            self.rd_rdy = 1 if self.rng.random() <= self.mem_rd_ready_prob else 0
            self.wr_rdy = 1 if self.rng.random() <= self.mem_wr_ready_prob else 0
        else:
            self.rd_rdy = 1
            self.wr_rdy = 1

        return (dv and d_rdy), bm_v, bm_pc

    async def reset(self, cycles: int = 5):
        self.mem.clear()
        self.rng = None
        self.rd_latency = 2
        self.reset_state()
        self.dut.rst_n.value = 0
        self.dut.disp_valid.value = 0
        self.dut.mem_rd_rvalid.value = 0
        await Timer(1, units="ns")
        for _ in range(cycles):
            await self.step_cycle(None)
        self.dut.rst_n.value = 1
        await Timer(1, units="ns")
        self.reset_state()
        for _ in range(2):
            await self.step_cycle(None)

    async def run_program(self, prog: dict[int, Uop], start_pc: int, exp_commits: list, max_cycles: int = 3000):
        """Speculatively fetch from prog following pred_taken, redirect on br_mispredict, and verify all commits!"""
        fetch_pc = start_pc
        for _ in range(max_cycles):
            u = prog.get(fetch_pc)
            accepted, misp, redir_pc = await self.step_cycle(u)
            if misp:
                fetch_pc = redir_pc
            elif accepted and u is not None:
                if u.op in (OP_BEQ, OP_BNE) and u.pred_taken:
                    fetch_pc = u.imm
                else:
                    fetch_pc = (fetch_pc + 4) & 0xFFFFFFFF
            if len(self.commits) >= len(exp_commits):
                # Drain a few cycles to ensure no spurious extra commits
                for _ in range(6):
                    await self.step_cycle(None)
                break

        got = [(pc, we, rd, wd) for (_, pc, we, rd, wd) in self.commits]
        assert got == exp_commits, (
            f"Commit trace mismatch!\nGot ({len(got)}): {got[:12]}\nExp ({len(exp_commits)}): {exp_commits[:12]}"
        )
