# Task 15: Streaming Reed-Solomon `RS(255,239)` Hardware FEC Decoder (`rs_fec_decoder`)

## 1. Overview

Implement a **Hardware Reed-Solomon `RS(255, 239)` Forward Error Correction (FEC) Decoder** (`rs_fec_decoder`) over $\text{GF}(2^8)$ capable of correcting up to **$t = 8$ arbitrary byte errors** per 255-byte codeword and detecting **uncorrectable ($> 8$ errors)** codewords without corrupting the received payload.

---

## 2. Galois Field & Code Parameters

| Parameter | Exact Specification |
| :--- | :--- |
| Code | Systematic `RS(N=255, K=239)`, error-correction capability $t = 8$ bytes ($2t = 16$ parity bytes) |
| Finite Field | $\text{GF}(2^8)$ defined by primitive polynomial $p(x) = x^8 + x^4 + x^3 + x^2 + 1 = \text{0x11D}$, primitive element $\alpha = \text{0x02}$ |
| Generator Polynomial | $g(x) = \prod_{j=0}^{15} (x - \alpha^j) = \prod_{j=0}^{15} (x + \alpha^j)$ (First Consecutive Root $b = 0$, roots $\alpha^0, \alpha^1, \dots, \alpha^{15}$) |
| Byte Transmission Order | **Highest-degree coefficient first**: byte `0` received/output is $r_{254}$ (first message byte), bytes `0..238` are message bytes $r_{254} \dots r_{16}$, bytes `239..254` are parity bytes $r_{15} \dots r_0$, with `in_last = 1` / `out_last = 1` on byte `254` ($r_0$). |
| Valid Codeword Condition | $C(\alpha^j) = \sum_{i=0}^{254} c_i (\alpha^j)^i = 0$ in $\text{GF}(2^8)$ for all $j \in \{0, 1, \dots, 15\}$. |

---

## 3. Top-Level Module & Interface Definition

**Top-level module name**: `rs_fec_decoder` (no required parameters).

| Port Name | Direction | Width | Reset Value & Description |
| :--- | :---: | :---: | :--- |
| `clk` | `input` | 1 | System clock (rising-edge triggered) |
| `rst_n` | `input` | 1 | Asynchronous active-low reset |
| `in_valid` | `input` | 1 | Input codeword byte valid |
| `in_ready` | `output` | 1 | Ready to accept input byte (reset `0`) |
| `in_data` | `input` | 8 | Received codeword byte ($r_{254}$ first, $r_0$ last) |
| `in_last` | `input` | 1 | Asserted `1` on byte `254` ($r_0$, end of 255-byte codeword) |
| `out_valid` | `output` | 1 | Output byte valid (reset `0`) |
| `out_ready` | `input` | 1 | Downstream consumer ready |
| `out_data` | `output` | 8 | Decoded 255-byte codeword ($c_{254}$ first, $c_0$ last) |
| `out_last` | `output` | 1 | Asserted `1` on byte `254` of output codeword |
| `out_err_cnt` | `output` | 4 | Number of corrected byte errors (`0..8`) for the current output codeword (`0` when `out_uncorr == 1`); MUST be valid and constant across all 255 beats of the output codeword |
| `out_uncorr` | `output` | 1 | `1` if the codeword has uncorrectable errors ($> 8$); MUST be valid and constant across all 255 beats of the output codeword |

### Exact Module Header Reference
```systemverilog
module rs_fec_decoder (
    input  logic       clk,
    input  logic       rst_n,
    input  logic       in_valid,
    output logic       in_ready,
    input  logic [7:0] in_data,
    input  logic       in_last,
    output logic       out_valid,
    input  logic       out_ready,
    output logic [7:0] out_data,
    output logic       out_last,
    output logic [3:0] out_err_cnt,
    output logic       out_uncorr
);
```

---

## 4. Functional & Protocol Requirements

1. **Zero-Error Codeword**: All 16 syndromes are `0` → output all 255 bytes unmodified with `out_uncorr = 0`, `out_err_cnt = 4'd0`.
2. **Correctable Codeword ($1 \le \nu \le 8$ byte errors)**:
   - Any combination of $1$ to $8$ corrupted byte positions anywhere in bytes `0..254` (data region, parity region, or spanning both, including boundary bytes `0` and `254`, random positions, or contiguous 8-byte bursts) with any non-zero XOR error values (`0x01..0xFF`) MUST be corrected to the exact original 255-byte codeword.
   - `out_uncorr` MUST be `0` and `out_err_cnt` MUST equal the exact number of corrected bytes $\nu \in \{1..8\}$ across all 255 output beats.
3. **Uncorrectable Codeword ($> 8$ byte errors)**:
   - When the decoder detects an uncorrectable codeword (e.g. error locator degree $> 8$, root count mismatch, zero derivative, or non-zero post-correction syndrome):
     - `out_uncorr` MUST be `1` and `out_err_cnt` MUST be `4'd0` across all 255 output beats.
     - `out_data` MUST output the **original unmodified received 255 bytes** (do NOT apply partial/bogus corrections!).
4. **Handshake & Backpressure**:
   - Supports arbitrary `in_valid` bubbles and `out_ready` stalls.
   - While `out_valid && !out_ready`, `out_data`, `out_last`, `out_err_cnt`, `out_uncorr`, and `out_valid` MUST remain completely stable.
   - Must cleanly process consecutive back-to-back codewords (including an uncorrectable codeword immediately followed by an 8-error correctable codeword).
5. **Latency Bound**: Each 255-byte codeword MUST complete decoding within `<= 1500` cycles under `in_valid = 1, out_ready = 1`.
6. **Reset**: On asynchronous `rst_n == 0`: `in_ready = 0`, `out_valid = 0`.

---

## 5. Verification Expectations
1. **`tb1_smoke`**: Reset outputs, 0-error passthrough, 1-error at byte 0 & byte 254 boundaries, 2-error correction.
2. **`tb2_protocol`**: Exact 1..8 error count sweep, 8-byte contiguous burst error, parity-only errors, back-to-back multi-codeword streaming, all-zero & all-`0xFF` codewords with 8 errors.
3. **`tb3_corner_error`**: Uncorrectable `9, 10, 12, 16`-error codewords (`out_uncorr = 1` + original bytes preserved), heavy `in_valid`/`out_ready` stalls with stability monitor, recovery right after uncorrectable codeword, mid-codeword async reset.
4. **`tb4_stress_rand`**: 25 randomized codewords (0..8 random/burst errors + >8 uncorrectable) with random backpressure checked byte-for-byte against an independent Python `GF(2^8)` `RS(255,239)` codec.
