# Task 16: Non-Blocking 2-Way Write-Back Cache with 4-Entry MSHR (`nb_cache_mshr`)

## 1. Overview

Implement a **Non-Blocking 2-Way Set-Associative Write-Back Cache Controller** (`nb_cache_mshr`) with a **4-Entry MSHR (Miss Status Holding Register)** and a **2-Entry Victim Write-Back Buffer**.
Unlike a blocking cache, this controller MUST concurrently serve **Hit-Under-Miss**, **Miss-Under-Miss** (including **out-of-order AXI4 refill returns** across distinct `RID`s), **MSHR Secondary-Miss Coalescing** (merging subsequent loads/stores to an already in-flight cache line without issuing duplicate AXI4 reads, while preserving byte-masked Store-to-Load ordering!), and **Victim Write-Buffer Coherency** (preventing a subsequent refill from overtaking an uncommitted dirty write-back and reading stale main memory).

---

## 2. Geometry & Top-Level Interface Definition

**Top-level module name**: `nb_cache_mshr` (no required parameters).

| Parameter | Fixed Value | Description |
| :--- | :---: | :--- |
| Ways / Sets / Line Size | `2` ways × `16` sets × `16` bytes (`4` × 32-bit words) | 512-byte total data capacity |
| Address Breakdown | `tag = addr[31:8]` (24b), `set = addr[7:4]` (4b), `word = addr[3:2]` (2b) | All CPU accesses are 32-bit word-aligned (`addr[1:0] == 2'b00`) |
| Replacement Policy | True 2-way LRU per set (prefer invalid way first) | Updated on every hit & refill install |
| Write Policy | Write-Back, Write-Allocate | Dirty evictions go to Victim Write-Buffer → AXI4 4-beat `INCR` write |
| MSHR Depth | `4` concurrent outstanding cache-line misses | Up to `4` merged CPU requests per MSHR entry |

### Exact Module Header Reference
```systemverilog
module nb_cache_mshr (
    input  logic        clk,
    input  logic        rst_n,
    // CPU Tagged Request / Out-of-Order Response Interface
    input  logic        cpu_req_valid,
    output logic        cpu_req_ready,
    input  logic [3:0]  cpu_req_id,
    input  logic        cpu_req_write,
    input  logic [31:0] cpu_req_addr,
    input  logic [31:0] cpu_req_wdata,
    input  logic [3:0]  cpu_req_wstrb,
    output logic        cpu_rsp_valid,
    input  logic        cpu_rsp_ready,
    output logic [3:0]  cpu_rsp_id,
    output logic        cpu_rsp_write,
    output logic [31:0] cpu_rsp_rdata,
    // AXI4 Master Interface (4-beat 16B INCR bursts, 4-bit IDs)
    output logic [3:0]  m_axi_arid,
    output logic [31:0] m_axi_araddr,
    output logic [7:0]  m_axi_arlen,
    output logic [2:0]  m_axi_arsize,
    output logic [1:0]  m_axi_arburst,
    output logic        m_axi_arvalid,
    input  logic        m_axi_arready,
    input  logic [3:0]  m_axi_rid,
    input  logic [31:0] m_axi_rdata,
    input  logic [1:0]  m_axi_rresp,
    input  logic        m_axi_rlast,
    input  logic        m_axi_rvalid,
    output logic        m_axi_rready,
    output logic [3:0]  m_axi_awid,
    output logic [31:0] m_axi_awaddr,
    output logic [7:0]  m_axi_awlen,
    output logic [2:0]  m_axi_awsize,
    output logic [1:0]  m_axi_awburst,
    output logic        m_axi_awvalid,
    input  logic        m_axi_awready,
    output logic [31:0] m_axi_wdata,
    output logic [3:0]  m_axi_wstrb,
    output logic        m_axi_wlast,
    output logic        m_axi_wvalid,
    input  logic        m_axi_wready,
    input  logic [3:0]  m_axi_bid,
    input  logic [1:0]  m_axi_bresp,
    input  logic        m_axi_bvalid,
    output logic        m_axi_bready
);
```

---

## 3. Mandatory Non-Blocking Microarchitectural Contracts

### 3.1 Mandatory Hit-Under-Miss
- While one or more cache-line misses are outstanding and stalled waiting for AXI4 `R` beats (e.g., frozen for 35+ cycles), any CPU Load or Store hitting an already-resident valid cache line MUST complete and return on `cpu_rsp_*` **BEFORE** the outstanding AXI4 miss returns!

### 3.2 Mandatory Miss-Under-Miss & Out-of-Order AXI4 Refill Returns
- When the CPU issues up to **4 misses to distinct sets/lines** while AXI4 `R` is held off, the cache MUST issue **all 4 distinct `m_axi_ar` requests** (with distinct `m_axi_arid`s, `arlen = 8'd3`, `arsize = 3'd2`, `arburst = 2'b01`, 16B-aligned `araddr = {addr[31:4], 4'b0000}`) concurrently!
- Downstream AXI4 memory may return those 4 refills in **any out-of-order `m_axi_rid` order** (including reverse order or beat-interleaved across different `m_axi_rid`s!). The cache MUST match every incoming `R` beat to its MSHR by `m_axi_rid` and complete each miss with its exact data.

### 3.3 Mandatory MSHR Secondary-Miss Coalescing & Merged Store-to-Load Ordering
- If a CPU Load or Store misses in the cache arrays, targets the **same 16B cache line `{tag, set}`** as an already-allocated in-flight MSHR entry, and that MSHR has room (supports at least 4 total requests per line):
  - The request MUST **coalesce (merge)** into the existing MSHR entry and MUST **NOT** issue a second AXI4 `AR` for that line!
  - When the single refill completes, all coalesced requests for that line MUST take effect in **exact FIFO arrival order**: e.g., if `Load(w0)` → `Store(w1, strb=0x5, 0x00AA00BB)` → `Load(w1)` merged into one MSHR, then the second `Load(w1)` MUST return the byte-merged word containing `0xAA` and `0xBB`, and the installed cache line MUST be marked **dirty**!

### 3.4 Victim Write-Buffer Coherency (No Stale-RAM Read!)
- When installing a refilled line evicts a dirty cache line, the dirty victim line is written back to AXI4 (`awlen = 8'd3`, `awsize = 3'd2`, `awburst = 2'b01`, `wstrb = 4'hF`, 16B-aligned `awaddr`).
- If a subsequent CPU Load or Store targets a line currently pending in the Victim Write-Buffer (whose AXI4 `B` response has NOT yet completed!), the cache MUST preserve coherency (either stall issuing the new refill until the write-back commits to AXI4, or serve coherently from the Write-Buffer) so it **NEVER** reads stale data from main memory!

### 3.5 Same-Set Conflicts, Response Ordering, & Reset
- Multiple misses targeting the **same set** (different tags) MUST NOT corrupt cache ways or overwrite an in-flight miss's data (stalling a new different-line miss to an already-missing set until the earlier miss installs is clean and deadlock-free).
- Every accepted CPU Load and Store returns a `cpu_rsp_valid` echoing `cpu_req_id` and `cpu_req_write` (`cpu_rsp_rdata = 0` for stores).
- While `cpu_rsp_valid && !cpu_rsp_ready` (or any AXI `*valid && !*ready`), outputs MUST remain completely stable.
- On asynchronous `rst_n == 0`: `cpu_req_ready = 0`, `cpu_rsp_valid = 0`, `m_axi_arvalid = 0`, `m_axi_awvalid = 0`, `m_axi_wvalid = 0`.

---

## 4. Verification Expectations
1. **`tb1_smoke`**: Reset outputs, cold read miss + hit (1 AR), write-allocate + partial `wstrb`, dirty eviction write-back.
2. **`tb2_protocol`**: **Hit-Under-Miss**, **Miss-Under-Miss with reverse OOO AXI4 `RID` returns**, **MSHR coalescing (strictly 1 AR) + merged Store-to-Load forwarding**, **Victim Write-Buffer coherency under stalled AXI `AW`/`B`**, same-set 3-way conflict & LRU eviction.
3. **`tb3_corner_error`**: 4-MSHR full & 4-deep merge saturation backpressure, heavy `cpu_rsp_ready` & AXI backpressure, partial-strobe write-miss + secondary writes + eviction verify, mid-refill async reset.
4. **`tb4_stress_rand`**: Randomized multi-set/hot-line loads & partial stores with out-of-order AXI4 latencies and heavy backpressure vs golden memory scoreboard.
