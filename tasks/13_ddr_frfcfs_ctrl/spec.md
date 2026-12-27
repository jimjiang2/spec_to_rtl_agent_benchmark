# Task 13: 4-Bank Open-Page DDR/SDRAM Out-of-Order FR-FCFS Controller (`ddr_frfcfs_ctrl`)

## 1. Overview

Implement a **4-Bank Open-Page DDR/SDRAM Memory Controller** (`ddr_frfcfs_ctrl`) featuring an **8-entry out-of-order FR-FCFS (First-Ready, First-Come First-Served) command scheduler**, **bank-level interleaving**, **strict same-address RAW/WAR/WAW hazard preservation**, **cycle-exact JEDEC timing compliance** (`tRCD`, `tRP`, `tRAS`, `tCAS`, `tWR`, `tWTR`, `tRTW`, `tRFC`), and **bounded-latency periodic Auto-Refresh (`tREFI`) preemption**.

```text
   Host Req/Rsp (ID + OOO)                                  4-Bank SDRAM / DDR PHY
  +----------------------+    +-------------------------+    +--------------------+
  | req_valid/ready      |--->| 8-Entry Lookahead Queue |    | ddr_cmd[2:0]       |
  | req_id/write/addr    |    | RAW/WAR/WAW Hazard Check|--->| ddr_bank/row/col   |
  | req_wdata/wstrb      |    | FR-FCFS Bank Scheduler  |    | ddr_pre_all        |
  |                      |    | 4-Bank Open-Row Tracker |    | ddr_wdata/wstrb    |
  | rsp_valid/ready      |<---| JEDEC Timing & Refresh  |<---| ddr_rdata/rvalid   |
  | rsp_id/write/rdata   |    +-------------------------+    +--------------------+
  +----------------------+
```

---

## 2. Parameters & Top-Level Interface Definition

**Top-level module name**: `ddr_frfcfs_ctrl`

| Parameter | Default | Description |
| :--- | :---: | :--- |
| `ADDR_WIDTH` | `18` | Word address width: `{row[7:0], bank[1:0], col[7:0]}` |
| `DATA_WIDTH` | `32` | Data word width (bits) |
| `ID_WIDTH` | `4` | Host transaction ID width |
| `QUEUE_DEPTH` | `8` | Lookahead scheduling queue depth |
| `T_RCD` | `3` | Min cycles from `ACT` to `RD`/`WR` (same bank) |
| `T_RP` | `3` | Min cycles from `PRE` to `ACT`/`REF` (same bank) |
| `T_RAS` | `7` | Min cycles from `ACT` to `PRE` (same bank) |
| `T_CAS` | `3` | Read latency: cycles from `RD` command to `ddr_rvalid` |
| `T_WR` | `3` | Min cycles from `WR` to `PRE` (same bank) |
| `T_WTR` | `2` | Min cycles from `WR` to `RD` (any bank) |
| `T_RTW` | `4` | Min cycles from `RD` to `WR` (any bank) |
| `T_RFC` | `8` | Min cycles from `REF` to `ACT`/`REF` (any bank) |
| `T_REFI` | `128` | Periodic Auto-Refresh interval in `clk` cycles (`0` = disabled) |

### Address Mapping (`ADDR_WIDTH = 18`)
- `col  = req_addr[7:0]` (8 bits, 256 columns per row)
- `bank = req_addr[9:8]` (2 bits, 4 independent banks `0..3`)
- `row  = req_addr[17:10]` (8 bits, 256 rows per bank)

### Exact Module Header Reference
```systemverilog
module ddr_frfcfs_ctrl #(
    parameter int ADDR_WIDTH  = 18,
    parameter int DATA_WIDTH  = 32,
    parameter int ID_WIDTH    = 4,
    parameter int QUEUE_DEPTH = 8,
    parameter int T_RCD       = 3,
    parameter int T_RP        = 3,
    parameter int T_RAS       = 7,
    parameter int T_CAS       = 3,
    parameter int T_WR        = 3,
    parameter int T_WTR       = 2,
    parameter int T_RTW       = 4,
    parameter int T_RFC       = 8,
    parameter int T_REFI      = 128
) (
    input  logic                    clk,
    input  logic                    rst_n,
    // Host Request Channel
    input  logic                    req_valid,
    output logic                    req_ready,
    input  logic [ID_WIDTH-1:0]     req_id,
    input  logic                    req_write,
    input  logic [ADDR_WIDTH-1:0]   req_addr,
    input  logic [DATA_WIDTH-1:0]   req_wdata,
    input  logic [DATA_WIDTH/8-1:0] req_wstrb,
    // Host Response Channel (returns for both Reads and Writes)
    output logic                    rsp_valid,
    input  logic                    rsp_ready,
    output logic [ID_WIDTH-1:0]     rsp_id,
    output logic                    rsp_write,
    output logic [DATA_WIDTH-1:0]   rsp_rdata,
    // SDRAM / DDR Command & Data Interface
    output logic [2:0]              ddr_cmd,
    output logic [1:0]              ddr_bank,
    output logic [7:0]              ddr_row,
    output logic [7:0]              ddr_col,
    output logic                    ddr_pre_all,
    output logic [DATA_WIDTH-1:0]   ddr_wdata,
    output logic [DATA_WIDTH/8-1:0] ddr_wstrb,
    input  logic [DATA_WIDTH-1:0]   ddr_rdata,
    input  logic                    ddr_rvalid
);
```

### SDRAM Command Encoding (`ddr_cmd[2:0]`)
| Code | Command | Semantics |
| :---: | :--- | :--- |
| `3'd0` | `CMD_NOP` | No operation (reset value) |
| `3'd1` | `CMD_ACT` | Open row `ddr_row` in closed bank `ddr_bank` |
| `3'd2` | `CMD_RD` | Read column `ddr_col` from currently open row in `ddr_bank`; SDRAM returns `ddr_rvalid=1, ddr_rdata` exactly `T_CAS` cycles later |
| `3'd3` | `CMD_WR` | Write `ddr_wdata` (masked by `ddr_wstrb`) to column `ddr_col` in currently open row in `ddr_bank` |
| `3'd4` | `CMD_PRE` | Close bank `ddr_bank` (if `ddr_pre_all == 0`) or close **all 4 banks** simultaneously (if `ddr_pre_all == 1`) |
| `3'd5` | `CMD_REF` | Auto-Refresh (all 4 banks MUST be closed and `tRP` satisfied!) |

---

## 3. Strict JEDEC Timing & Protocol Invariants

Every single `ddr_cmd != CMD_NOP` sampled on `posedge clk` MUST obey ALL of the following rules (the testbench checks every cycle and fails on any 1-cycle violation):
1. **Bank State Machine**:
   - After reset, all 4 banks are **CLOSED**.
   - `CMD_ACT(b, r)` is ONLY legal when bank `b` is **CLOSED**. Bank `b` becomes **OPEN** at row `r`.
   - `CMD_RD(b, c)` / `CMD_WR(b, c)` is ONLY legal when bank `b` is **OPEN** at the target request's row.
   - `CMD_PRE` closes bank `b` (or all banks if `ddr_pre_all == 1`); precharging an already-closed bank is a harmless no-op (`ddr_pre_all=1` is legal whenever all currently-open banks satisfy `tRAS` and `tWR`).
   - `CMD_REF` is ONLY legal when **ALL 4 banks are CLOSED**!
2. **Exact Cycle-Spacing Constraints** (if command 1 is latched at cycle `t1` and command 2 at cycle `t2`, `t2 - t1 >= T_XXX`):
   - `ACT(b) → RD(b) / WR(b)`: `>= T_RCD`
   - `PRE(b) → ACT(b)`: `>= T_RP`
   - `PRE(any) → REF`: `>= T_RP` (all banks)
   - `ACT(b) → PRE(b)`: `>= T_RAS`
   - `WR(b) → PRE(b)`: `>= T_WR`
   - `WR(any) → RD(any)`: `>= T_WTR`
   - `RD(any) → WR(any)`: `>= T_RTW`
   - `REF → ACT(any) / REF`: `>= T_RFC`

---

## 4. Mandatory FR-FCFS Out-of-Order Scheduling & Hazard Rules

### 4.1 Open-Page Policy
- After a `CMD_RD` or `CMD_WR`, keep the bank **OPEN** (do NOT auto-precharge!) so subsequent accesses to the same row in that bank execute as zero-overhead **Row Hits** without `PRE`/`ACT`.

### 4.2 Mandatory Out-of-Order Row-Hit Overtaking (FR-FCFS)
- Scheduling priority every cycle:
  1. **Periodic Refresh (`ref_pending > 0`)**: Stop launching new `ACT`/`RD`/`WR`, precharge any open banks as soon as `tRAS`/`tWR` allow, wait `tRP`, and issue `CMD_REF`.
  2. **Ready Hazard-Free Row-Hit (`CMD_RD` / `CMD_WR`)**: Pick the **oldest** queue entry that has **no same-address hazard** with any older entry, targets an **already-open row** in its bank, satisfies all CAS timing constraints (`tRCD`, `tWTR`/`tRTW`), and has guaranteed response-buffer space.
  3. **Bank Preparation (`CMD_ACT` / `CMD_PRE`)**: If no Row-Hit CAS can issue this cycle, pick the oldest eligible entry needing `ACT` (bank closed, `tRP`/`tRFC` ready) or `PRE` (bank open to a different row, no hazard-free queued hit for that open row, `tRAS`/`tWR` ready).
- **Anti-In-Order Contract**: If the queue contains `[Older: Bank 0 Row-Miss, Younger: Bank 1 Row-Hit]`, the controller **MUST** issue and complete the Younger Bank 1 Row-Hit **BEFORE** the Older Bank 0 Row-Miss!

### 4.3 Strict Same-Address Hazard Preservation (`RAW`, `WAR`, `WAW`)
- Two queued requests with the **exact same `req_addr`** MUST execute in **strict FIFO arrival order**:
  - **RAW** (`WR(X)` then `RD(X)`): `RD(X)` MUST NOT overtake `WR(X)` and MUST read the updated value.
  - **WAR** (`RD(X)` then `WR(X)`): `WR(X)` MUST NOT overtake `RD(X)`; `RD(X)` MUST read the old value.
  - **WAW** (`WR1(X)` then `WR2(X)`): `WR2(X)` MUST NOT overtake `WR1(X)`.

### 4.4 Host Response & Backpressure
- Both Read and Write requests return a completion on `rsp_*` echoing `req_id` and `req_write` (`rsp_rdata = 0` for writes).
- While `rsp_valid && !rsp_ready`, `rsp_id`, `rsp_write`, and `rsp_rdata` MUST remain completely stable, and the controller MUST throttle new CAS issues so no returning `ddr_rdata` is ever dropped!
- When `T_REFI > 0`, `CMD_REF` MUST fire periodically (within `T_REFI + 40` cycles of each interval) even under continuous full-rate host traffic.

---

## 5. Verification Expectations
1. **`tb1_smoke`**: Reset NOP state, single W/R (`ACT` + `CAS`), open-page row hit (zero extra `PRE`/`ACT`), partial `req_wstrb`.
2. **`tb2_protocol`**: **Mandatory FR-FCFS row-hit overtaking row-miss**, 4-bank interleaved parallelism, strict **RAW/WAR/WAW** same-address hazard preservation, row-conflict `PRE+ACT+CAS`, `tWTR` & `tRTW` turnaround checks.
3. **`tb3_corner_error`**: Periodic Auto-Refresh under continuous traffic, 8-entry queue saturation + heavy `rsp_ready` backpressure (zero dropped reads), heavy row-thrashing, mid-transaction async reset.
4. **`tb4_stress_rand`**: 250+ randomized multi-bank/row reads & writes with hot-spot same-address hazards, refresh preemption, and random backpressure vs golden memory scoreboard & cycle-exact JEDEC timing monitor.
