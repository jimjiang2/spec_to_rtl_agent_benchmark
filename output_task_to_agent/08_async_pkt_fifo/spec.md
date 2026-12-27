# Task 08: Dual-Clock Packet-Aware Async AXI-Stream FIFO (`async_pkt_fifo`)

## 1. Overview

Implement an **asynchronous dual-clock, packet-aware Store-and-Forward AXI-Stream FIFO** (`async_pkt_fifo`) bridging independent write (`s_clk`) and read (`m_clk`) clock domains.
Unlike a naive beat-by-beat async FIFO, this design MUST guarantee:
1. **Store-and-Forward (Packet-Level Commit)**: Zero beats of an incoming packet may appear on `m_axis_*` until the entire packet (`s_axis_tlast == 1`) is received cleanly without error or overflow.
2. **Safe Multi-Beat Commit CDC**: Because a packet commit advances the committed write pointer by `K >= 1` beats in a single cycle (multi-bit jump!), a naive Gray-code pointer jump is **unsafe**. The commit pointer MUST cross from `s_clk` to `m_clk` cleanly (e.g., req/ack toggle handshake CDC) with zero metastability corruption across arbitrary/irrational clock ratios (`1:7`, `7:1`, `10ns vs 13.7ns`).
3. **Atomic Packet Drop & Write-Pointer Rollback**:
   - If `s_axis_tuser_err == 1` on **any** beat of a packet (first, middle, or `tlast`), the entire packet is discarded upon `tlast`: the speculative write pointer rolls back atomically to the packet start (reclaiming all RAM entries!), zero bytes leak to `m_axis_*`, and `drop_err_cnt` increments by 1.
   - When `drop_on_overflow == 1`, `s_axis_tready` remains `1'b1` (non-blocking ingress); if a packet runs out of FIFO space mid-packet (or exceeds `DEPTH` beats), all beats of that packet are sunk until `tlast`, the write pointer rolls back atomically, zero bytes leak, and `drop_ovf_cnt` increments by 1.
4. **Strict AXI-Stream Master Compliance**: Once `m_axis_tvalid == 1`, `m_axis_tvalid`, `m_axis_tdata`, `m_axis_tkeep`, and `m_axis_tlast` MUST remain completely stable until `m_axis_tvalid && m_axis_tready`.

```text
   s_clk domain                                            m_clk domain
  +-------------------------------------+     CDC     +-----------------------------+
  | s_axis_* -> Speculative WR Ptr      |  Req/Ack    | Committed WR Ptr (synced)   |
  |             Committed WR Ptr -------+------------>|  -> Dual-Port RAM Read      |
  |             Rollback on Err/Ovf     |             |  -> Registered m_axis_*     |
  |             drop_err_cnt / ovf_cnt  |<------------+---- Gray-coded RD Ptr       |
  +-------------------------------------+   2-FF Sync +-----------------------------+
```

---

## 2. Parameters & Top-Level Interface Definition

**Top-level module name**: `async_pkt_fifo`

| Parameter | Default | Description |
| :--- | :---: | :--- |
| `DATA_WIDTH` | `32` | AXI-Stream data width in bits (multiple of 8) |
| `ADDR_WIDTH` | `6` | Address width (`DEPTH = 2**ADDR_WIDTH = 64` beats) |

| Port Name | Direction | Width | Clock Domain | Reset / Idle Value & Description |
| :--- | :---: | :---: | :---: | :--- |
| `s_clk` | `input` | 1 | `s_clk` | Ingress (write) clock |
| `s_rst_n` | `input` | 1 | async | Active-low async reset for `s_clk` domain |
| `s_axis_tvalid` | `input` | 1 | `s_clk` | Ingress beat valid |
| `s_axis_tready` | `output` | 1 | `s_clk` | Ingress ready (`0` during reset) |
| `s_axis_tdata` | `input` | `DATA_WIDTH` | `s_clk` | Ingress data |
| `s_axis_tkeep` | `input` | `DATA_WIDTH/8` | `s_clk` | Ingress byte keep mask |
| `s_axis_tlast` | `input` | 1 | `s_clk` | End-of-packet marker |
| `s_axis_tuser_err` | `input` | 1 | `s_clk` | Packet error flag (if `1` on ANY beat of packet, drop entire packet) |
| `drop_on_overflow` | `input` | 1 | `s_clk` | `0` = backpressure (`tready=0` when full); `1` = never stall, drop overflowing packet atomically |
| `drop_err_cnt` | `output` | 16 | `s_clk` | Count of packets dropped due to `s_axis_tuser_err` (reset `0`) |
| `drop_ovf_cnt` | `output` | 16 | `s_clk` | Count of packets dropped due to overflow in `drop_on_overflow=1` mode (reset `0`) |
| `s_fifo_level` | `output` | `ADDR_WIDTH+1` | `s_clk` | Live FIFO beat occupancy (`0..DEPTH`) in `s_clk` domain (reset `0`) |
| `m_clk` | `input` | 1 | `m_clk` | Egress (read) clock (asynchronous to `s_clk`) |
| `m_rst_n` | `input` | 1 | async | Active-low async reset for `m_clk` domain |
| `m_axis_tvalid` | `output` | 1 | `m_clk` | Egress beat valid (reset `0`) |
| `m_axis_tready` | `input` | 1 | `m_clk` | Egress ready |
| `m_axis_tdata` | `output` | `DATA_WIDTH` | `m_clk` | Egress data |
| `m_axis_tkeep` | `output` | `DATA_WIDTH/8` | `m_clk` | Egress byte keep mask |
| `m_axis_tlast` | `output` | 1 | `m_clk` | Egress end-of-packet marker |
| `m_fifo_level` | `output` | `ADDR_WIDTH+1` | `m_clk` | Committed unread beat occupancy (`0..DEPTH`) in `m_clk` domain (reset `0`) |

### Exact Module Header Reference
```systemverilog
module async_pkt_fifo #(
    parameter int DATA_WIDTH = 32,
    parameter int ADDR_WIDTH = 6
) (
    input  logic                    s_clk,
    input  logic                    s_rst_n,
    input  logic                    s_axis_tvalid,
    output logic                    s_axis_tready,
    input  logic [DATA_WIDTH-1:0]   s_axis_tdata,
    input  logic [DATA_WIDTH/8-1:0] s_axis_tkeep,
    input  logic                    s_axis_tlast,
    input  logic                    s_axis_tuser_err,
    input  logic                    drop_on_overflow,
    output logic [15:0]             drop_err_cnt,
    output logic [15:0]             drop_ovf_cnt,
    output logic [ADDR_WIDTH:0]     s_fifo_level,

    input  logic                    m_clk,
    input  logic                    m_rst_n,
    output logic                    m_axis_tvalid,
    input  logic                    m_axis_tready,
    output logic [DATA_WIDTH-1:0]   m_axis_tdata,
    output logic [DATA_WIDTH/8-1:0] m_axis_tkeep,
    output logic                    m_axis_tlast,
    output logic [ADDR_WIDTH:0]     m_fifo_level
);
```

---

## 3. Detailed Functional & Corner-Case Rules

1. **Store-and-Forward Commit**:
   - Beats written before `s_axis_tlast == 1` are stored speculatively at `wr_spec_ptr`, while `wr_commit_ptr` stays at the start of the current packet.
   - `m_axis_tvalid` MUST remain `0` for a packet until its `tlast` beat is accepted without error or overflow and `wr_commit_ptr` crosses to `m_clk`.
   - Single-beat packets (`tlast == 1` on the first beat) MUST commit cleanly and support back-to-back single-beat streaming.
2. **Error Drop (`s_axis_tuser_err`)**:
   - If `s_axis_tuser_err == 1` on ANY beat (beat 0, intermediate beat, or `tlast`), mark the current packet as errored (`pkt_err_sticky = 1`).
   - Once marked errored, the FIFO MUST sink remaining beats of the packet (even if the FIFO is full, so upstream never deadlocks) without overwriting committed entries.
   - Upon the `tlast` handshake: roll back `wr_spec_ptr <= wr_commit_ptr`, clear `pkt_err_sticky`, and increment `drop_err_cnt <= drop_err_cnt + 1`.
   - Priority: if a packet has BOTH `s_axis_tuser_err` and overflow, `drop_err_cnt` takes priority (increment `drop_err_cnt` only, not both).
3. **Overflow Handling**:
   - **`drop_on_overflow == 0` (Backpressure Mode)**: When FIFO is full (`(wr_spec_ptr - rd_ptr_sync) == DEPTH`) and the current packet is NOT already errored, `s_axis_tready = 0` until read space frees up. (Valid packets in backpressure mode have length `<= DEPTH`.)
   - **`drop_on_overflow == 1` (Drop-on-Overflow Mode)**: `s_axis_tready = 1` (except during reset). If any beat arrives when FIFO is full (`(wr_spec_ptr - rd_ptr_sync) == DEPTH`), mark `pkt_ovf_sticky = 1`, do NOT overwrite RAM, sink all remaining beats until `tlast`, then on `tlast` roll back `wr_spec_ptr <= wr_commit_ptr`, clear `pkt_ovf_sticky`, and increment `drop_ovf_cnt <= drop_ovf_cnt + 1` (unless `pkt_err_sticky || s_axis_tuser_err` took priority).
   - Oversized packets (`> DEPTH` beats) in `drop_on_overflow == 1` mode MUST be cleanly dropped via this mechanism without corrupting previously committed packets.
4. **Reset**:
   - Asserting both `s_rst_n = 0` and `m_rst_n = 0` resets all pointers, CDC synchronizers, drop counters, levels (`0`), and sets `s_axis_tready = 0`, `m_axis_tvalid = 0`. Subsequent traffic after release operates cleanly.

---

## 4. Deliverables

Place your synthesizable RTL files (`.sv` and/or `.v`) in `rtl/` with top-level module `async_pkt_fifo`.
