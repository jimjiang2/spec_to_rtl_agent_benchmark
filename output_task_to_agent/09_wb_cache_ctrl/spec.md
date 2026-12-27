# Task 09: 2-Way Set-Associative Write-Back Cache Controller (`wb_cache_ctrl`)

## 1. Overview

Implement a **2-Way Set-Associative Write-Back Cache Controller** (`wb_cache_ctrl`) bridging a synchronous CPU request/response interface to a downstream **Full AXI4 Burst** memory interface.

### Cache Geometry (Default Parameters)
- **Sets**: `NUM_SETS = 16` (`index = addr[7:4]`)
- **Ways**: `2` (exact 1-bit per-set **LRU** replacement)
- **Line Size**: `4` words × `32` bits = `16` bytes (`word_off = addr[3:2]`, `byte_off = addr[1:0]`, `tag = addr[31:8]`)
- **Total Capacity**: `16 × 2 × 16 = 512` bytes
- **Policies**: Write-Back, Write-Allocate, Strict AXI4 4-beat `INCR` burst refill/eviction, Coherent Non-Cacheable 1-beat bypass, Line Invalidate, and Full Cache Flush.

```text
   CPU Interface                              wb_cache_ctrl                                AXI4 Master
  +--------------+     +---------------------------------------------------------+     +----------------+
  | req_valid/rdy|---->| Tag/Valid/Dirty Arrays [16 sets x 2 ways] + LRU [16]    |     | AW/W/B (Burst) |
  | req_op/addr  |     | Data SRAM [16 sets x 2 ways x 4 words]                  |---->|  4-beat WB /   |
  | req_cacheable|     | Coherent NC Bypass + FLUSH_ALL + INVALIDATE_LINE FSM    |<----|  1-beat NC     |
  | resp_valid/rd|<----| Hit / Miss / WB Telemetry Counters                      |     | AR/R   (Burst) |
  +--------------+     +---------------------------------------------------------+     +----------------+
```

---

## 2. Parameters & Top-Level Interface Definition

**Top-level module name**: `wb_cache_ctrl`

| Parameter | Default | Description |
| :--- | :---: | :--- |
| `ADDR_WIDTH` | `32` | Byte address width |
| `DATA_WIDTH` | `32` | Word data width (`STRB_WIDTH = 4`) |
| `NUM_SETS` | `16` | Number of sets (power of 2; `INDEX_BITS = $clog2(NUM_SETS)`) |

| Port Group | Port Name | Dir | Width | Reset Value & Description |
| :--- | :--- | :---: | :---: | :--- |
| Clock/Reset | `clk`, `rst_n` | in | 1 | Rising-edge clock, async active-low reset |
| CPU Request | `cpu_req_valid` | in | 1 | Request valid |
| | `cpu_req_ready` | out | 1 | Request ready (`0` during reset) |
| | `cpu_req_op` | in | 2 | `2'b00`=READ, `2'b01`=WRITE, `2'b10`=INVALIDATE_LINE, `2'b11`=FLUSH_ALL |
| | `cpu_req_cacheable` | in | 1 | `1`=cacheable, `0`=non-cacheable bypass (for READ/WRITE) |
| | `cpu_req_addr` | in | 32 | Word-aligned byte address (`[1:0]=2'b00`) |
| | `cpu_req_wdata` | in | 32 | Write data |
| | `cpu_req_wstrb` | in | 4 | Byte write enables |
| CPU Response | `cpu_resp_valid` | out | 1 | Response valid (reset `0`; stable until `cpu_resp_ready`) |
| | `cpu_resp_ready` | in | 1 | CPU ready to accept response |
| | `cpu_resp_rdata` | out | 32 | Read data (for READ ops; `0` otherwise) |
| | `cpu_resp_err` | out | 1 | `1` if any AXI4 response (`bresp`/`rresp`) during this request was non-OKAY |
| Telemetry | `stat_hit_cnt` | out | 32 | Total cacheable READ/WRITE hits (reset `0`) |
| | `stat_miss_cnt` | out | 32 | Total cacheable READ/WRITE misses (reset `0`) |
| | `stat_wb_cnt` | out | 32 | Total dirty line write-backs performed (reset `0`) |
| AXI4 Write | `m_axi_awaddr` | out | 32 | Write address (16B-aligned for 4-beat WB; word-aligned for 1-beat NC) |
| | `m_axi_awlen` | out | 8 | Burst length - 1 (`8'd3` for cache line WB, `8'd0` for NC write) |
| | `m_axi_awsize` | out | 3 | `3'b010` (4 bytes/beat) |
| | `m_axi_awburst` | out | 2 | `2'b01` (`INCR`) |
| | `m_axi_awvalid` / `m_axi_awready` | out / in | 1 | AW handshake (`awvalid` reset `0`) |
| | `m_axi_wdata` / `m_axi_wstrb` | out | 32 / 4 | Write beat data and byte strobes (`4'hF` for WB; `cpu_req_wstrb` for NC) |
| | `m_axi_wlast` | out | 1 | Asserted on final write beat |
| | `m_axi_wvalid` / `m_axi_wready` | out / in | 1 | W handshake (`wvalid` reset `0`) |
| | `m_axi_bresp` | in | 2 | Write response (`2'b00`=OKAY, non-zero=ERR) |
| | `m_axi_bvalid` / `m_axi_bready` | in / out | 1 | B handshake (`bready` reset `0`) |
| AXI4 Read | `m_axi_araddr` | out | 32 | Read address (16B-aligned for 4-beat refill; word-aligned for 1-beat NC) |
| | `m_axi_arlen` | out | 8 | Burst length - 1 (`8'd3` for cache line refill, `8'd0` for NC read) |
| | `m_axi_arsize` | out | 3 | `3'b010` (4 bytes/beat) |
| | `m_axi_arburst` | out | 2 | `2'b01` (`INCR`) |
| | `m_axi_arvalid` / `m_axi_arready` | out / in | 1 | AR handshake (`arvalid` reset `0`) |
| | `m_axi_rdata` / `m_axi_rresp` | in | 32 / 2 | Read beat data & response |
| | `m_axi_rlast` | in | 1 | Final read beat indicator |
| | `m_axi_rvalid` / `m_axi_rready` | in / out | 1 | R handshake (`rready` reset `0`) |

### Exact Module Header Reference
```systemverilog
module wb_cache_ctrl #(
    parameter int ADDR_WIDTH = 32,
    parameter int DATA_WIDTH = 32,
    parameter int NUM_SETS   = 16
) (
    input  logic                    clk,
    input  logic                    rst_n,
    // CPU Request
    input  logic                    cpu_req_valid,
    output logic                    cpu_req_ready,
    input  logic [1:0]              cpu_req_op,
    input  logic                    cpu_req_cacheable,
    input  logic [ADDR_WIDTH-1:0]   cpu_req_addr,
    input  logic [DATA_WIDTH-1:0]   cpu_req_wdata,
    input  logic [DATA_WIDTH/8-1:0] cpu_req_wstrb,
    // CPU Response
    output logic                    cpu_resp_valid,
    input  logic                    cpu_resp_ready,
    output logic [DATA_WIDTH-1:0]   cpu_resp_rdata,
    output logic                    cpu_resp_err,
    // Telemetry
    output logic [31:0]             stat_hit_cnt,
    output logic [31:0]             stat_miss_cnt,
    output logic [31:0]             stat_wb_cnt,
    // Downstream AXI4 Master
    output logic [ADDR_WIDTH-1:0]   m_axi_awaddr,
    output logic [7:0]              m_axi_awlen,
    output logic [2:0]              m_axi_awsize,
    output logic [1:0]              m_axi_awburst,
    output logic                    m_axi_awvalid,
    input  logic                    m_axi_awready,
    output logic [DATA_WIDTH-1:0]   m_axi_wdata,
    output logic [DATA_WIDTH/8-1:0] m_axi_wstrb,
    output logic                    m_axi_wlast,
    output logic                    m_axi_wvalid,
    input  logic                    m_axi_wready,
    input  logic [1:0]              m_axi_bresp,
    input  logic                    m_axi_bvalid,
    output logic                    m_axi_bready,
    output logic [ADDR_WIDTH-1:0]   m_axi_araddr,
    output logic [7:0]              m_axi_arlen,
    output logic [2:0]              m_axi_arsize,
    output logic [1:0]              m_axi_arburst,
    output logic                    m_axi_arvalid,
    input  logic                    m_axi_arready,
    input  logic [DATA_WIDTH-1:0]   m_axi_rdata,
    input  logic [1:0]              m_axi_rresp,
    input  logic                    m_axi_rlast,
    input  logic                    m_axi_rvalid,
    output logic                    m_axi_rready
);
```

---

## 3. Exact Behavioral Rules

### 3.1 Cacheable READ (`op=2'b00, cacheable=1`) & WRITE (`op=2'b01, cacheable=1`)
1. **Hit** (Way `w` ∈ {0, 1} has `valid[set][w] && tag[set][w] == req_tag`):
   - Increment `stat_hit_cnt`. Update `lru[set] <= ~w`.
   - **READ Hit**: Return `data[set][w][word_off]` with `cpu_resp_err = 0` without any AXI4 transaction.
   - **WRITE Hit**: Merge `cpu_req_wdata` into `data[set][w][word_off]` using byte enables `cpu_req_wstrb`, set `dirty[set][w] <= 1`, return response with `cpu_resp_err = 0` without any AXI4 transaction.
2. **Miss**:
   - Increment `stat_miss_cnt`.
   - **Victim Selection**:
     - If `!valid[set][0]`, select `victim = 0`.
     - Else if `!valid[set][1]`, select `victim = 1`.
     - Else select `victim = lru[set]` (exact least-recently-used way!).
   - **Dirty Eviction (if `valid[set][victim] && dirty[set][victim]`)**:
     - Perform a 4-beat AXI4 `INCR` write burst (`awaddr = {tag[set][victim], set, 4'b0000}`, `awlen = 3`, `awsize = 2`, `awburst = 2'b01`, `wstrb = 4'hF`, beats 0..3 = words 0..3 of victim line), wait for `B` response, and increment `stat_wb_cnt`.
     - Record any non-zero `bresp` into sticky `err_flag`.
   - **Line Refill**:
     - Perform a 4-beat AXI4 `INCR` read burst (`araddr = {req_tag, set, 4'b0000}`, `arlen = 3`, `arsize = 2`, `arburst = 2'b01`), storing beats 0..3 into `data[set][victim][0..3]`. Record any non-zero `rresp` into sticky `err_flag`.
   - **Completion**:
     - If no refill read error occurred: set `valid[set][victim] <= 1`, `tag[set][victim] <= req_tag`, update `lru[set] <= ~victim`.
     - For **WRITE Miss (Write-Allocate)**: merge `cpu_req_wdata` using `cpu_req_wstrb` into `data[set][victim][word_off]` and set `dirty[set][victim] <= 1` (else `dirty <= 0` for READ Miss).
     - Return `cpu_resp_valid = 1` with `cpu_resp_rdata` (for READ) and `cpu_resp_err = err_flag`.

### 3.2 Coherent Non-Cacheable Bypass (`cacheable=0`, `op=READ` or `op=WRITE`)
- Does **NOT** allocate into the cache and does **NOT** increment `stat_hit_cnt` or `stat_miss_cnt`.
- **Coherency Check**:
  - If `cpu_req_addr` hits a **valid & dirty** line in way `w`: MUST first write back that 4-word line via AXI4 4-beat burst (incrementing `stat_wb_cnt`), then set `valid[set][w] <= 0, dirty[set][w] <= 0`.
  - If `cpu_req_addr` hits a **valid & clean** line in way `w` during a **Non-Cacheable WRITE**: MUST invalidate that line (`valid[set][w] <= 0`) so no stale clean copy persists.
- **Bypass Transfer**:
  - **NC READ**: Issue 1-beat AXI4 read (`araddr = cpu_req_addr`, `arlen = 0`, `arsize = 2`, `arburst = 2'b01`) and return `m_axi_rdata` + error flag.
  - **NC WRITE**: Issue 1-beat AXI4 write (`awaddr = cpu_req_addr`, `awlen = 0`, `awsize = 2`, `awburst = 2'b01`, `wdata = cpu_req_wdata`, `wstrb = cpu_req_wstrb`, `wlast = 1`), wait for `B` response, return error flag.

### 3.3 Maintenance Operations
- **`INVALIDATE_LINE` (`op = 2'b10`)**:
  - If `cpu_req_addr` hits a valid line in way `w`, clear `valid[set][w] <= 0, dirty[set][w] <= 0` **without** writing back to memory. Return `cpu_resp_valid = 1, cpu_resp_err = 0`.
- **`FLUSH_ALL` (`op = 2'b11`)**:
  - Scan all `NUM_SETS × 2` cache lines. For every line where `valid && dirty`, write back its 4 words to AXI4 memory (`awlen = 3, wstrb = 4'hF`), increment `stat_wb_cnt`, and clear `dirty <= 0` (keeping `valid == 1` so subsequent reads still hit cleanly!).
  - When all dirty lines have been flushed, return `cpu_resp_valid = 1` with `cpu_resp_err` reflecting any `bresp != 0`.

### 3.4 Protocol Stability & Reset
- All AXI4 Master outputs (`awvalid/awaddr/...`, `wvalid/wdata/wlast/...`, `arvalid/araddr/...`) and `cpu_resp_valid/rdata/err` MUST remain completely stable while `valid == 1 && ready == 0`.
- On async `rst_n == 0`: clear all `valid`, `dirty`, `lru`, telemetry counters, and deassert all `valid`/`ready` outputs cleanly.

---

## 4. Deliverables

Place your synthesizable RTL files (`.sv` and/or `.v`) in `rtl/` with top-level module `wb_cache_ctrl`.
