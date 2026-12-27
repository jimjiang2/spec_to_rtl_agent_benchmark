# Task 07: 7-bit I2C Slave Register File — 36 MHz Sync Clock (`i2c_slave_sync`)

## 1. Overview

Implement a **synchronous-clocked 7-bit ID I2C Slave** (`i2c_slave_sync`) driven by a **36 MHz system clock (`clk`)** and capable of operating reliably on an I2C bus up to **3 MHz `scl`** (≥ 12× oversampling ratio, as well as standard 100 kHz / 400 kHz / 1 MHz speeds).
The slave synchronizes external asynchronous `scl_i` and `sda_i` inputs into the `clk` domain, detects `START`, Repeated `START` (`Sr`), and `STOP` synchronously, and operates an internal **256 × 8-bit** register bank with automatic address increment.

```text
   I2C Master (up to 3 MHz SCL)        i2c_slave_sync (36 MHz clk domain)
  +----------+    scl_i     +----------------------------------------------------+
  |          |------------->|  2-FF Sync & Edge Detect (scl_i, sda_i -> clk)     |
  |   I2C    |    sda_i     |  Sync START / Sr / STOP Detector                   |
  |  Master  |------------->|  7-bit ID Matcher + Sync FSM + Auto-Inc reg_ptr    |
  |          |<-------------|  Internal Register Bank [256 x 8-bit]              |
  +----------+   sda_oen    +----------------------------------------------------+
                                                    ^
                                                clk (36 MHz), rst_n
```

---

## 2. Parameters & Top-Level Interface Definition

**Top-level module name**: `i2c_slave_sync`

| Parameter | Default | Description |
| :--- | :---: | :--- |
| `SLAVE_ADDR` | `7'h50` | 7-bit I2C slave device ID |

| Port Name | Direction | Width | Clock Domain | Reset / Idle Value & Description |
| :--- | :---: | :---: | :---: | :--- |
| `clk` | `input` | 1 | `clk` | 36 MHz system clock (`T_clk ≈ 27.78 ns`, rising-edge triggered) |
| `rst_n` | `input` | 1 | async | Asynchronous active-low reset (clears 256×8b regs & `reg_ptr` to `0`, `sda_oen = 1'b1`) |
| `scl_i` | `input` | 1 | async | External I2C SCL bus input (up to **3 MHz**, asynchronous to `clk`) |
| `sda_i` | `input` | 1 | async | Sensed external open-drain I2C SDA bus input (asynchronous to `clk`) |
| `sda_oen` | `output` | 1 | `clk` | Active-low open-drain SDA drive enable (`0` = pull SDA low; `1` = release / Hi-Z; reset/idle `1'b1`) |

### Exact Module Header Reference
```systemverilog
module i2c_slave_sync #(
    parameter logic [6:0] SLAVE_ADDR = 7'h50
) (
    input  logic clk,
    input  logic rst_n,
    input  logic scl_i,
    input  logic sda_i,
    output logic sda_oen
);
```

---

## 3. Clocking, Synchronization & Timing Requirements

- **Pure Synchronous Design**: ALL flip-flops MUST be clocked exclusively by `posedge clk` (NEVER use `scl_i` or `sda_i` as a clock!).
- **Input Synchronization**: Both `scl_i` and `sda_i` are asynchronous to `clk` and MUST pass through at least a 2-FF synchronizer into the `clk` domain before edge detection (`scl_rise`, `scl_fall`, `sda_rise`, `sda_fall`).
- **3 MHz Bus Speed Budget (`f_clk = 36 MHz`, `f_scl <= 3 MHz`)**:
  - At `f_scl = 3 MHz` (`T_scl = 333.3 ns` ≈ 12 `clk` cycles: 6 cycles LOW, 6 cycles HIGH), the synchronizer + FSM output latency MUST be small enough (`<= 4` `clk` cycles after external `scl_i` falling edge) that `sda_oen` (ACK and read data bits) settles cleanly before the next `scl_i` rising edge across arbitrary `clk`/`scl_i` phase offsets!
  - Likewise, `START`/`Sr`/`STOP` detection (`sda_fall`/`sda_rise` while synchronized `scl` is high) MUST detect cleanly at 3 MHz where `scl` high duration is 6 `clk` cycles (3 cycles before and 3 cycles after the `sda` transition).

---

## 4. Protocol & Register Semantics (256 × 8-bit)

Identical functional protocol to standard 7-bit I2C register slaves:
1. **Single & Burst Write with Auto-Increment**:
   `START -> {SLAVE_ADDR, 0} (ACK) -> reg_addr (ACK) -> wdata[0] (ACK) -> wdata[1] (ACK) -> ... -> STOP`
   - First data byte sets `reg_ptr <= reg_addr`. Each subsequent byte writes `reg_mem[reg_ptr] <= wdata` and increments `reg_ptr <= reg_ptr + 8'd1` (wrapping `0xFF -> 0x00`).
2. **Combined Write-Then-Repeated-START-Read**:
   `START -> {SLAVE_ADDR, 0} (ACK) -> reg_addr (ACK) -> Sr -> {SLAVE_ADDR, 1} (ACK) -> rdata[0] (M_ACK) -> ... -> rdata[k] (M_NACK) -> STOP`
3. **Chained Repeated START Sequences**:
   Arbitrary `W -> Sr -> R -> Sr -> W -> Sr -> R -> ... -> STOP` chains without intermediate `STOP`.
4. **Current-Address Read**:
   `START -> {SLAVE_ADDR, 1} (ACK) -> rdata[0] (M_ACK) -> ... -> (M_NACK) -> STOP` starting at current `reg_ptr`.
5. **Non-Matching 7-bit ID**:
   Respond NACK (`sda_oen = 1'b1`), ignore all following bytes until next `START`/`Sr`/`STOP`, and preserve `reg_ptr` & `reg_mem`.
6. **Reset**:
   Async `rst_n = 0` immediately releases `sda_oen = 1'b1`, resets all 256 registers and `reg_ptr` to `8'h00`, and returns the FSM to idle.

---

## 5. Deliverables

Place your synthesizable RTL files (`.sv` and/or `.v`) in `rtl/` with top-level module `i2c_slave_sync`.
