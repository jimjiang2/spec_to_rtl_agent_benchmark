# Task 14: IEEE-754 Exact FP32 Fused Multiply-Add Unit (`fp32_fma_unit`)

## 1. Overview

Implement an **IEEE-754-2008 / RISC-V compliant Single-Precision (`FP32`) Fused Multiply-Add (FMA) Unit** (`fp32_fma_unit`) that computes:

$$\text{res} = \text{round}_{\text{rm}}(A \times B + C)$$

with a **single rounding step** (infinite intermediate precision), full **subnormal (denormal)** input and output support, all **5 IEEE-754 / RISC-V rounding modes** (`RNE`, `RTZ`, `RDN`, `RUP`, `RMM`), exact special-value handling (`±0`, `±Inf`, `sNaN`, `qNaN`), exact **5-bit exception flags** (`NV`, `DZ`, `OF`, `UF`, `NX` using **tininess after rounding**), and pipelined `valid`/`ready` flow control with tag passthrough.

---

## 2. Top-Level Module & Interface Definition

**Top-level module name**: `fp32_fma_unit` (no required parameters).

| Port Name | Direction | Width | Reset Value & Description |
| :--- | :---: | :---: | :--- |
| `clk` | `input` | 1 | System clock (rising-edge triggered) |
| `rst_n` | `input` | 1 | Asynchronous active-low reset |
| `in_valid` | `input` | 1 | Input transaction valid |
| `in_ready` | `output` | 1 | Input ready (reset `0`) |
| `in_a` | `input` | 32 | IEEE-754 FP32 multiplicand `A` |
| `in_b` | `input` | 32 | IEEE-754 FP32 multiplier `B` |
| `in_c` | `input` | 32 | IEEE-754 FP32 addend `C` |
| `in_rm` | `input` | 3 | Rounding mode (`000`=RNE, `001`=RTZ, `010`=RDN, `011`=RUP, `100`=RMM) |
| `in_tag` | `input` | 8 | User transaction tag forwarded untouched to `out_tag` |
| `out_valid` | `output` | 1 | Output result valid (reset `0`) |
| `out_ready` | `input` | 1 | Downstream consumer ready |
| `out_res` | `output` | 32 | Rounded IEEE-754 FP32 result |
| `out_fflags` | `output` | 5 | Exception flags `{NV, DZ, OF, UF, NX}` |
| `out_tag` | `output` | 8 | Matching tag from corresponding input |

### Exact Module Header Reference
```systemverilog
module fp32_fma_unit (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        in_valid,
    output logic        in_ready,
    input  logic [31:0] in_a,
    input  logic [31:0] in_b,
    input  logic [31:0] in_c,
    input  logic [2:0]  in_rm,
    input  logic [7:0]  in_tag,
    output logic        out_valid,
    input  logic        out_ready,
    output logic [31:0] out_res,
    output logic [4:0]  out_fflags,
    output logic [7:0]  out_tag
);
```

---

## 3. Exact IEEE-754-2008 / RISC-V Functional Contract

### 3.1 Rounding Modes (`in_rm[2:0]`)
| Code | Mode | Rule |
| :---: | :---: | :--- |
| `3'b000` | `RNE` | Round to Nearest, ties to Even |
| `3'b001` | `RTZ` | Round Towards Zero (truncate magnitude) |
| `3'b010` | `RDN` | Round Down (towards `−∞`) |
| `3'b011` | `RUP` | Round Up (towards `+∞`) |
| `3'b100` | `RMM` | Round to Nearest, ties to Max Magnitude (away from zero) |

### 3.2 Exception Flags (`out_fflags[4:0]`)
- `out_fflags[4]` = **`NV`** (Invalid Operation)
- `out_fflags[3]` = **`DZ`** (Divide by Zero — always `1'b0` for FMA)
- `out_fflags[2]` = **`OF`** (Overflow — always accompanied by `NX = 1`)
- `out_fflags[1]` = **`UF`** (Underflow — **tininess after rounding**: set `1` iff the exact result is non-zero, **inexact** (`NX = 1`), AND the **rounded** result has exponent `0` i.e. magnitude `< 2^-126`! Notably, if a subnormal rounds up to `±2^-126` (`0x0080_0000` / `0x8080_0000`), `UF` MUST be `0` while `NX = 1`!)
- `out_fflags[0]` = **`NX`** (Inexact — set `1` whenever the rounded result differs from the infinite-precision exact mathematical value `A*B + C`, or on overflow)

### 3.3 Special Values & Canonical NaN
- **Canonical Quiet NaN**: Whenever any NaN is produced, `out_res` MUST be **`32'h7FC0_0000`**.
- **NaN & Invalid Operations**:
  - `sNaN`: `exp == 8'hFF && frac != 0 && frac[22] == 0`. Any `sNaN` input → `out_res = 32'h7FC0_0000`, `NV = 1`.
  - `(±0) × (±Inf) + C`: **ALWAYS** sets `NV = 1` and returns `32'h7FC0_0000`, **even if `C` is a `qNaN`** (IEEE-754-2008 §7.2 / RISC-V F specification).
  - Any `qNaN` input (without `sNaN` and without `0 × Inf`) → `out_res = 32'h7FC0_0000`, `NV = 0`.
  - `(+Inf) + (−Inf)` or `(−Inf) + (+Inf)` (opposite-sign infinite `A×B` and `C`) → `out_res = 32'h7FC0_0000`, `NV = 1`.
- **Infinities**:
  - Same-sign infinities or single infinite term (with no `NV`/NaN) → `±Inf` (`{sign, 8'hFF, 23'h0}`), `fflags = 5'b00000`.
- **Signed Zero Rules**:
  - Let `sign_p = A[31] ^ B[31]` and `sign_c = C[31]`.
  - If `A×B == ±0` and `C == ±0`:
    - Same sign (`sign_p == sign_c`): result is `{sign_p, 31'h0}`, `fflags = 0`.
    - Opposite signs (`sign_p != sign_c`): result is `-0.0` (`32'h8000_0000`) if `rm == RDN`, else `+0.0` (`32'h0000_0000`), `fflags = 0`.
  - If non-zero `A×B` and non-zero `C` cancel to **exact zero** (`A×B + C == 0`):
    - Result is `-0.0` (`32'h8000_0000`) if `rm == RDN`, else `+0.0` (`32'h0000_0000`), `fflags = 0`.
  - If a non-zero tiny value underflows to zero: preserve its exact mathematical sign (`±0.0`), with `UF = 1, NX = 1`.
- **Overflow Behavior**:
  - When rounded exponent `>= 255`: set `OF = 1, NX = 1`.
  - Return `±Inf` for `RNE`, `RMM`, `(RDN && sign==1)`, `(RUP && sign==0)`.
  - Return `±MAX_FINITE` (`{sign, 8'hFE, 23'h7FFFFF}`) for `RTZ`, `(RDN && sign==0)`, `(RUP && sign==1)`.

---

## 4. Pipelining, Backpressure, & Reset Contract

- **In-Order Pipelined Execution**: Results MUST emerge in strict input arrival order (`out_tag` matches `in_tag`).
- **Throughput Requirement**: Under continuous `in_valid = 1, out_ready = 1`, the unit MUST sustain an average throughput of **`<= 2` cycles per FMA operation** (e.g., 1 op/cycle pipelined design; slow multi-dozen-cycle serial implementations will fail!).
- **Backpressure Stability**: While `out_valid && !out_ready`, `out_res`, `out_fflags`, `out_tag`, and `out_valid` MUST remain completely constant until `out_ready == 1`, and no in-flight operations may be dropped or duplicated.
- **Reset**: On asynchronous `rst_n == 0`: `out_valid = 0`, `in_ready = 0`.

---

## 5. Verification Expectations
1. **`tb1_smoke`**: Reset state, exact normal FMA ops, tag passthrough & throughput check, single-vs-double rounding proof vectors.
2. **`tb2_protocol`**: All 5 rounding modes (`RNE/RTZ/RDN/RUP/RMM`), full subnormal inputs/outputs, 48-bit catastrophic cancellation, overflow to `Inf` vs `MAX_FINITE`, exact signed-zero rules.
3. **`tb3_corner_error`**: Tininess-after-rounding boundary (`0x007FFFFF -> 0x00800000`), `sNaN`/`qNaN`/`0*Inf+qNaN`/`Inf-Inf` `NV` rules, extreme exponent-gap sticky-bit & sub-borrow traps, `out_ready` backpressure stability, mid-pipeline async reset.
4. **`tb4_stress_rand`**: 2,000+ adversarial TestFloat-style boundary + random FP32 FMA vectors across all 5 rounding modes verified bit-for-bit against an arbitrary-precision Python `Fraction` IEEE-754 oracle.
