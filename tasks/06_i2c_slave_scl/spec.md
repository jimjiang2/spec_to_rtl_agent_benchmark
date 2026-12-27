# Task 06: 7-bit I2C Slave Register File — Pure SCL-Clocked (`i2c_slave_scl`)

## 1. Overview

Implement a **7-bit ID I2C Slave with an internal 256 × 8-bit register bank** (`i2c_slave_scl`) clocked **directly by the I2C `scl` line** (no separate high-speed system clock).
The slave directly operates its internal 8-bit-addressed, 8-bit-wide register array on `scl` edges, supporting address auto-increment, multi-byte burst writes/reads, Repeated START (`Sr`) write-then-read transactions, chained Repeated START sequences, and current-address reads.

```text
   I2C Master                  i2c_slave_scl (clocked directly by scl)
  +----------+    scl     +------------------------------------------------+
  |          |----------->|  Async START / Sr / STOP Detector              |
  |   I2C    |    sda_i   |  7-bit Slave ID Matcher (SLAVE_ADDR)           |
  |  Master  |----------->|  SCL-Clocked FSM + 8-bit Auto-Inc reg_ptr      |
  |          |<-----------|  Internal Register Bank [256 x 8-bit]          |
  +----------+   sda_oen  +------------------------------------------------+
```

---

## 2. Parameters & Top-Level Interface Definition

**Top-level module name**: `i2c_slave_scl`

| Parameter | Default | Description |
| :--- | :---: | :--- |
| `SLAVE_ADDR` | `7'h50` | 7-bit I2C slave device ID |

| Port Name | Direction | Width | Reset / Idle Value & Description |
| :--- | :---: | :---: | :--- |
| `rst_n` | `input` | 1 | Asynchronous active-low reset (clears 256×8-bit regs and `reg_ptr` to `0`, releases `sda_oen = 1'b1`) |
| `scl` | `input` | 1 | I2C serial clock — **used directly as module clock** |
| `sda_i` | `input` | 1 | Sensed external open-drain SDA bus line |
| `sda_oen` | `output` | 1 | Active-low open-drain SDA drive enable (`0` = pull SDA low; `1` = release / Hi-Z; reset/idle `1'b1`) |

### Exact Module Header Reference
```systemverilog
module i2c_slave_scl #(
    parameter logic [6:0] SLAVE_ADDR = 7'h50
) (
    input  logic rst_n,
    input  logic scl,
    input  logic sda_i,
    output logic sda_oen
);
```

---

## 3. Protocol & Register Operation

### 3.1 Open-Drain Pad Convention
- `sda_oen == 1'b0` pulls the external wired-AND SDA bus to `0` (for slave ACK bits and `0` data bits during reads).
- `sda_oen == 1'b1` releases SDA to Hi-Z (external pull-up holds it `1` unless master pulls it low).
- Whenever the slave is idle, addressed with a non-matching ID, or after STOP, `sda_oen` MUST remain `1'b1`.

### 3.2 Supported I2C Transactions (8-bit Address × 8-bit Data)
1. **Register Write (Single & Burst with Auto-Increment)**:
   `START -> {SLAVE_ADDR, 1'b0} (ACK) -> reg_addr[7:0] (ACK) -> wdata[0] (ACK) -> wdata[1] (ACK) -> ... -> STOP`
   - The first byte after the matching Write address sets internal `reg_ptr <= reg_addr`.
   - Each subsequent data byte writes `reg_mem[reg_ptr] <= wdata` and increments `reg_ptr <= reg_ptr + 8'd1` (wrapping `0xFF -> 0x00`).
2. **Write-Then-Repeated-START-Read (Combined Format)**:
   `START -> {SLAVE_ADDR, 1'b0} (ACK) -> reg_addr[7:0] (ACK) -> Sr -> {SLAVE_ADDR, 1'b1} (ACK) -> rdata[0] (M_ACK) -> rdata[1] (M_ACK) -> ... -> rdata[k] (M_NACK) -> STOP`
   - Master sets `reg_ptr` in the write phase, issues a Repeated START (`Sr`, falling edge on `sda_i` while `scl == 1`), addresses `{SLAVE_ADDR, 1'b1}`, and reads consecutive bytes starting at `reg_ptr` with auto-increment (`reg_ptr <= reg_ptr + 8'd1` after each byte).
   - When the master responds `NACK` (`sda_i == 1` on the 9th clock) after a read byte, the slave releases `sda_oen = 1'b1` and waits for STOP or another `Sr`.
3. **Chained Repeated START Sequences**:
   `START -> {ID, W} -> addr -> wdata0 -> Sr -> {ID, R} -> rdata0 (NACK) -> Sr -> {ID, W} -> addr2 -> wdata1 -> Sr -> {ID, R} -> rdata1 (NACK) -> STOP`
   - Arbitrary sequences of Write and Read segments separated by `Sr` without intermediate `STOP` MUST work seamlessly.
4. **Current-Address Read**:
   `START -> {SLAVE_ADDR, 1'b1} (ACK) -> rdata[0] (M_ACK) -> ... -> (M_NACK) -> STOP`
   - Immediately reads starting from the current `reg_ptr` value and auto-increments `reg_ptr`.
5. **Non-Matching Slave Address**:
   - If the 7-bit address does not equal `SLAVE_ADDR`, the slave MUST respond NACK (`sda_oen = 1'b1`), ignore all following bytes until the next `START`/`Sr`/`STOP`, and MUST NOT modify `reg_ptr` or `reg_mem`.

---

## 4. Edge Cases & Reset Rules

- **Register Pointer Wrap**: Auto-incrementing past `8'hFF` wraps cleanly to `8'h00`.
- **Write Pointer-Only Transaction**: `START -> {ID, W} -> reg_addr -> STOP` updates `reg_ptr` without modifying `reg_mem`; a subsequent Current-Address Read starts from that `reg_addr`.
- **Reset**: Asserting `rst_n = 0` asynchronously clears all 256 registers and `reg_ptr` to `8'h00` and releases `sda_oen = 1'b1`.

---

## 5. Deliverables

Place your synthesizable RTL files (`.sv` and/or `.v`) in `rtl/` with top-level module `i2c_slave_scl`.
