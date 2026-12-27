# Task 17: Out-of-Order Tomasulo Execution Engine (`ooo_tomasulo_core`)

## 1. Overview

Implement a **Compact Out-of-Order Tomasulo Execution Core** (`ooo_tomasulo_core`) operating on pre-decoded 32-bit micro-ops with `16` architectural registers (`R0..R15`, `R0` hardwired to `0`).
The core MUST implement **out-of-order execution with strict in-order retirement** via an **8-entry Reorder Buffer (ROB)**, **Register Alias Table (RAT)** register renaming (eliminating WAR/WAW hazards), multi-cycle functional units (**ALU**, **MUL**, **DIVU**, **LSQ**), **Common Data Bus (CDB)** wakeup & bypass, **non-speculative Store commit** (stores write to memory ONLY at ROB head), **Store-to-Load forwarding** with memory disambiguation, and **exact speculative branch misprediction rollback** (squashing all younger operations and restoring the exact pre-branch RAT state).

---

## 2. Top-Level Module & Interface Definition

**Top-level module name**: `ooo_tomasulo_core` (no required parameters).

### Micro-Op Encoding (`disp_op[3:0]`)
| Code | Mnemonic | Semantics | Functional Unit |
| :---: | :--- | :--- | :--- |
| `4'd0` | `OP_ADD` | `Rd = Rs1 + Rs2` (mod $2^{32}$) | ALU (1 cycle) |
| `4'd1` | `OP_SUB` | `Rd = Rs1 - Rs2` (mod $2^{32}$) | ALU (1 cycle) |
| `4'd2` | `OP_XOR` | `Rd = Rs1 ^ Rs2` | ALU (1 cycle) |
| `4'd3` | `OP_ADDI` | `Rd = Rs1 + imm` (mod $2^{32}$) | ALU (1 cycle) |
| `4'd4` | `OP_MUL` | `Rd = (Rs1 * Rs2)[31:0]` | MUL (3 cycles) |
| `4'd5` | `OP_DIVU` | `Rd = (Rs2 == 0) ? 32'hFFFF_FFFF : (Rs1 / Rs2)` (unsigned) | DIVU (6 cycles) |
| `4'd6` | `OP_LD` | `Rd = MEM[(Rs1 + imm) & ~3]` (or forwarded from older uncommitted `ST`) | LSQ / Memory |
| `4'd7` | `OP_ST` | `MEM[(Rs1 + imm) & ~3] = Rs2` with byte mask `disp_strb[3:0]` (commits ONLY at ROB head!) | LSQ / Memory |
| `4'd8` | `OP_BEQ` | Taken iff `Rs1 == Rs2`; mispredict if `actual_taken != disp_pred_taken` | Branch / ALU |
| `4'd9` | `OP_BNE` | Taken iff `Rs1 != Rs2`; mispredict if `actual_taken != disp_pred_taken` | Branch / ALU |

- **`R0` Hardwired Zero**: Reading `Rs1 == 0` or `Rs2 == 0` ALWAYS yields `32'h0000_0000`; writing `Rd == 0` is discarded (`commit_we == 0`).

### Exact Module Header Reference
```systemverilog
module ooo_tomasulo_core (
    input  logic        clk,
    input  logic        rst_n,
    // Pre-Decoded Micro-Op Dispatch Interface
    input  logic        disp_valid,
    output logic        disp_ready,
    input  logic [3:0]  disp_op,
    input  logic [31:0] disp_pc,
    input  logic [3:0]  disp_rd,
    input  logic [3:0]  disp_rs1,
    input  logic [3:0]  disp_rs2,
    input  logic [31:0] disp_imm,
    input  logic [3:0]  disp_strb,
    input  logic        disp_pred_taken,
    // External Data Memory Read Port (for LD)
    output logic        mem_rd_valid,
    input  logic        mem_rd_ready,
    output logic [31:0] mem_rd_addr,
    input  logic        mem_rd_rvalid,
    input  logic [31:0] mem_rd_rdata,
    // External Data Memory Write Port (for non-speculative ST at ROB head)
    output logic        mem_wr_valid,
    input  logic        mem_wr_ready,
    output logic [31:0] mem_wr_addr,
    output logic [31:0] mem_wr_wdata,
    output logic [3:0]  mem_wr_wstrb,
    // In-Order Architectural Commit Trace
    output logic        commit_valid,
    output logic [31:0] commit_pc,
    output logic        commit_we,
    output logic [3:0]  commit_rd,
    output logic [31:0] commit_wdata,
    // Branch Misprediction Redirect
    output logic        br_mispredict,
    output logic [31:0] br_redirect_pc,
    // Common Data Bus (CDB) Broadcast Observability
    output logic        cdb_valid,
    output logic [31:0] cdb_pc
);
```

---

## 3. Mandatory Out-of-Order Microarchitectural Contracts

### 3.1 Mandatory Out-of-Order Execution + Strict In-Order Commit
- Independent younger instructions MUST execute out-of-order ahead of older multi-cycle instructions (`DIVU`, `MUL`, or slow `LD`):
  - Specifically, when an older `DIVU` (6 cycles) or stalled `LD` is followed by an independent `ADD`, `cdb_valid` MUST observe the younger `ADD`'s `cdb_pc` **BEFORE** the older `DIVU`/`LD` completes!
- **Strict In-Order Retirement**: `commit_valid` MUST retire instructions in exact program dispatch order (`commit_pc` strictly follows non-squashed program order), pulsing `commit_we = 1` with exact `commit_rd` and `commit_wdata` for register-writing ops where `rd != 0` (`commit_we = 0` for `OP_ST`, `OP_BEQ`, `OP_BNE`, or `rd == 0`).

### 3.2 Full Register Renaming (WAR & WAW Hazard Elimination)
- The RAT MUST rename destination registers to ROB tags so that younger instructions overwriting a register (`WAR` or `WAW`) execute cleanly without corrupting older instructions' source operands or final architectural register state.

### 3.3 Exact Speculative Branch Misprediction Squash & RAT Rollback
- For `OP_BEQ` / `OP_BNE`, compute `actual_taken` and `correct_pc = actual_taken ? disp_imm : (disp_pc + 32'd4)`.
- If `actual_taken != disp_pred_taken`:
  - Pulse `br_mispredict = 1` for 1 cycle with `br_redirect_pc = correct_pc`. On the cycle `br_mispredict == 1`, `disp_ready` MUST be `0` so the fetch frontend redirects cleanly to `br_redirect_pc` without dispatching a stale wrong-path micro-op on the redirect cycle.
  - **Squash ALL younger speculative instructions** in the ROB, functional units, and memory pipelines (ZERO younger instructions may ever assert `commit_valid` or `mem_wr_valid`!).
  - **Exact RAT Rollback**: Restore the RAT so that every architectural register points to the **youngest surviving pre-branch ROB entry** that writes it (or back to the architectural register file if no surviving in-flight entry writes it). Specifically, if `R1` was written by an in-flight pre-branch instruction AND overwritten again by a squashed post-branch instruction, subsequent post-redirect instructions reading `R1` MUST receive the pre-branch in-flight value!
  - The mispredicted branch itself STILL retires in-order on `commit_valid` (`commit_we = 0`).

### 3.4 Non-Speculative Store Commit, Store-to-Load Forwarding, & Memory Disambiguation
- **`OP_ST` Non-Speculative Commit**: A store MUST NEVER assert `mem_wr_valid` until it is at the **ROB head** (guaranteed non-speculative!).
- **Memory Disambiguation**: A load `OP_LD` MUST NOT read from `mem_rd` while any strictly older `OP_ST` in the ROB still has an unresolved address.
- **Store-to-Load Forwarding**: When a load's word-aligned address matches one or more strictly older uncommitted `OP_ST` entries in the ROB:
  - It MUST observe the **youngest** matching older store (never an older store or stale external RAM!).
  - For a full-word (`strb == 4'hF`) ready older store, the load forwards the store's data directly while the store is still uncommitted in the ROB!
  - For a partial-strobe (`strb != 4'hF`) older store, the load MUST wait for the store to commit (or merge coherently) so partial byte writes are reflected with 100% accuracy!

### 3.5 Same-Cycle CDB Wakeup & Reset
- An instruction dispatched on the exact same cycle its source tag broadcasts on the CDB MUST capture the CDB value cleanly (no missed wakeup!).
- On asynchronous `rst_n == 0`: `disp_ready = 0`, `mem_rd_valid = 0`, `mem_wr_valid = 0`, `commit_valid = 0`, `br_mispredict = 0`, `cdb_valid = 0`.

---

## 4. Verification Expectations
1. **`tb1_smoke`**: Reset & `R0` hardwired-zero, ALU/MUL/DIVU arithmetic, basic `LD`/`ST`, predicted branch.
2. **`tb2_protocol`**: **Mandatory OOO CDB execution + in-order commit**, **WAR/WAW renaming**, **exact branch misprediction squash + chained pre-branch RAT rollback (0 speculative stores)**, **Store-to-Load forwarding (youngest older store + partial strobe)**, **memory disambiguation behind unresolved store address**.
3. **`tb3_corner_error`**: Same-cycle CDB+dispatch wakeup, 8-entry ROB saturation + slow 15-cycle memory stalls, `DIVU`-by-0 + chained branch mispredicts, mid-execution async reset.
4. **`tb4_stress_rand`**: 200+ randomized instruction streams with RAW/WAR/WAW hazards, multi-cycle `MUL`/`DIVU`, hot-address `LD`/`ST`, and speculative branch mispredictions verified commit-by-commit against a golden ISA simulator.
