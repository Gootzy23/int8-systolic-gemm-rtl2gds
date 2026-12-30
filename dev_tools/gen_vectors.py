#!/usr/bin/env python3
"""
Development-only deterministic test vector generator for the INT8 GEMM accelerator.
Generates static W=8 (8 uppercase hex chars + LF per line) .hex files into sim/vectors/.
Acceptance regression runs purely in Icarus Verilog without invoking Python.
"""

import os
import random

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_DIR = os.path.dirname(SCRIPT_DIR)
VEC_DIR = os.path.join(PROJECT_DIR, "sim", "vectors")
NEG_DIR = os.path.join(VEC_DIR, "neg")

INT32_MAX = 0x7FFFFFFF
INT32_MIN = -0x80000000


def post_proc(acc: int, bias: int, bias_en: int, relu_en: int, quant_en: int, shift_amt: int) -> int:
    """Bit-exact 34-bit signed hardware post-processing golden model."""
    s = acc + (bias if bias_en else 0)
    if relu_en and s < 0:
        s = 0
    if quant_en:
        if shift_amt == 0:
            shifted = s
        else:
            # Half toward +inf in 34-bit signed arithmetic
            shifted = (s + (1 << (shift_amt - 1))) >> shift_amt
        if shifted > 127:
            out = 127
        elif shifted < -128:
            out = -128
        else:
            out = shifted
    else:
        if s > INT32_MAX:
            out = INT32_MAX
        elif s < INT32_MIN:
            out = INT32_MIN
        else:
            out = s
    return out & 0xFFFFFFFF


def matmul_golden(A, B, bias, bias_en=0, relu_en=0, quant_en=0, shift_amt=0):
    """Compute row-major M x N output words after exact post-processing."""
    M = len(A)
    K = len(A[0])
    N = len(B[0])
    assert len(B) == K and len(bias) == N
    out = []
    for r in range(M):
        for c in range(N):
            acc = 0
            for k in range(K):
                acc += A[r][k] * B[k][c]
            out.append(post_proc(acc, bias[c], bias_en, relu_en, quant_en, shift_amt))
    return out


def pack_a_words(A):
    """Pack M x K INT8 matrix A into (M/4)*K 32-bit words: word ti*K+k, byte i = A[4*ti+i, k]."""
    M = len(A)
    K = len(A[0])
    assert M % 4 == 0
    words = []
    for ti in range(M // 4):
        for k in range(K):
            w = 0
            for i in range(4):
                v = A[4 * ti + i][k]
                assert -128 <= v <= 127
                w |= (v & 0xFF) << (8 * i)
            words.append(w)
    return words


def pack_b_words(B):
    """Pack K x N INT8 matrix B into (N/4)*K 32-bit words: word tj*K+k, byte j = B[k, 4*tj+j]."""
    K = len(B)
    N = len(B[0])
    assert N % 4 == 0
    words = []
    for tj in range(N // 4):
        for k in range(K):
            w = 0
            for j in range(4):
                v = B[k][4 * tj + j]
                assert -128 <= v <= 127
                w |= (v & 0xFF) << (8 * j)
            words.append(w)
    return words


def write_hex(path, words):
    """Write strictly 8 uppercase hex chars + LF per line."""
    with open(path, "w", encoding="ascii", newline="\n") as f:
        for w in words:
            f.write(f"{w & 0xFFFFFFFF:08X}\n")


def save_dataset(prefix, A, B, bias, golden, extra_goldens=None):
    write_hex(os.path.join(VEC_DIR, f"{prefix}_a.hex"), pack_a_words(A))
    write_hex(os.path.join(VEC_DIR, f"{prefix}_b.hex"), pack_b_words(B))
    write_hex(os.path.join(VEC_DIR, f"{prefix}_bias.hex"), [b & 0xFFFFFFFF for b in bias])
    write_hex(os.path.join(VEC_DIR, f"{prefix}_golden.hex"), golden)
    if extra_goldens:
        for suffix, g in extra_goldens.items():
            write_hex(os.path.join(VEC_DIR, f"{prefix}_{suffix}.hex"), g)


def rand_mat(rng, rows, cols):
    return [[rng.randint(-128, 127) for _ in range(cols)] for _ in range(rows)]


def rand_bias(rng, n, lo=-5000, hi=5000):
    return [rng.randint(lo, hi) for _ in range(n)]


def gen_basic_4x4_k8():
    """
    M=4, N=4, K=8 with signed extremes (-128/+127) AND exact zero outputs.
    Row 3 outputs are all distinct and non-zero for last-row arbitration checks.
    """
    A = [
        [-128, -128, -128, -128, -128, -128, -128, -128],
        [  64,  -64,   32,  -32,   16,  -16,    8,   -8],
        [ 127, -127,  127, -127,   10,  -10,   20,  -20],
        [ -128, 127,  -55,   89,  -33,   77,  -11,   99],
    ]
    B = [
        [-128,  127,   10,   42],
        [-128,  127,   10,  -15],
        [-128,  127,   20,   63],
        [-128,  127,   20,  -88],
        [-128,  127,   30,  111],
        [-128,  127,   30,  -47],
        [-128,  127,   40,   29],
        [-128,  127,   40, -128],
    ]
    bias = [100, -250, 512, -1024]
    golden_raw = matmul_golden(A, B, bias, bias_en=0, relu_en=0, quant_en=0, shift_amt=0)
    # Verify signed extremes and zero outputs exist
    assert golden_raw[0] == 131072, f"Expected +131072 at [0,0], got {golden_raw[0]}"
    assert golden_raw[1] == (-130048 & 0xFFFFFFFF), f"Expected -130048 at [0,1]"
    assert golden_raw[4] == 0, "Expected exact zero at [1,0]"
    assert golden_raw[5] == 0, "Expected exact zero at [1,1]"
    assert golden_raw[6] == 0, "Expected exact zero at [1,2]"
    assert golden_raw[10] == 0, "Expected exact zero at [2,2]"
    # Row 3 all distinct and non-zero
    row3 = golden_raw[12:16]
    assert len(set(row3)) == 4 and all(v != 0 for v in row3), f"Row 3 not distinct non-zero: {row3}"

    # Post-processed variant: bias_en=1, relu_en=1, quant_en=1, shift_amt=4 (POST_CFG=0x27)
    golden_post = matmul_golden(A, B, bias, bias_en=1, relu_en=1, quant_en=1, shift_amt=4)
    # Shift=24 valid edge case: bias_en=1, relu_en=0, quant_en=1, shift_amt=24 (POST_CFG=0xC5)
    golden_s24 = matmul_golden(A, B, bias, bias_en=1, relu_en=0, quant_en=1, shift_amt=24)

    save_dataset(
        "basic_4x4_k8",
        A,
        B,
        bias,
        golden_raw,
        extra_goldens={
            "post_golden": golden_post,
            "s24_golden": golden_s24,
        },
    )
    return golden_raw


def gen_sweep_18pt(rng):
    """Generate M=4, N=4 for K in {1, 4, 8, 16, 32, 64} with bias_en=1."""
    for K in [1, 4, 8, 16, 32, 64]:
        A = rand_mat(rng, 4, K)
        B = rand_mat(rng, K, 4)
        bias = rand_bias(rng, 4, -2000, 2000)
        # Ensure extremes appear in K=1 and K=64
        if K == 1:
            A[0][0] = -128
            B[0][0] = -128
            A[1][0] = -128
            B[0][1] = 127
        elif K == 64:
            A[0][0] = -128
            B[0][0] = -128
            A[3][63] = 127
            B[63][3] = -128
        golden = matmul_golden(A, B, bias, bias_en=1, relu_en=0, quant_en=0, shift_amt=0)
        save_dataset(f"sweep_k{K}", A, B, bias, golden)


def gen_k5(rng):
    """Non-multiple-of-4 K=5 test."""
    A = rand_mat(rng, 4, 5)
    B = rand_mat(rng, 5, 4)
    bias = rand_bias(rng, 4, -1000, 1000)
    golden = matmul_golden(A, B, bias, bias_en=1, relu_en=0, quant_en=0, shift_amt=0)
    save_dataset("k5", A, B, bias, golden)


def gen_tile_8x8_k8(rng):
    """Multi-tile M=8, N=8, K=8 (4 tiles) test."""
    A = rand_mat(rng, 8, 8)
    B = rand_mat(rng, 8, 8)
    bias = rand_bias(rng, 8, -4000, 4000)
    golden = matmul_golden(A, B, bias, bias_en=1, relu_en=0, quant_en=0, shift_amt=0)
    save_dataset("tile_8x8_k8", A, B, bias, golden)


def gen_max_64x64_k64(rng):
    """Maximum supported dimensions M=64, N=64, K=64 (256 tiles, max addr 1023)."""
    A = rand_mat(rng, 64, 64)
    B = rand_mat(rng, 64, 64)
    bias = rand_bias(rng, 64, -10000, 10000)
    # Put signed extremes at the very last tile / last k to exercise addr 1023
    A[63][63] = -128
    B[63][63] = -128
    golden = matmul_golden(A, B, bias, bias_en=1, relu_en=0, quant_en=0, shift_amt=0)
    assert len(pack_a_words(A)) == 1024
    assert len(pack_b_words(B)) == 1024
    assert len(bias) == 64
    assert len(golden) == 4096
    save_dataset("max_64x64_k64", A, B, bias, golden)


def gen_post_corners():
    """
    Crafted M=4, N=4, K=4 corner cases for 34-bit post-processing:
      - post_a:    quant=1, relu=0, bias=1, shift=1 (half toward +inf: -3->-1, +3->+2, clamp +-127/-128)
      - post_a_s0: quant=1, relu=0, bias=1, shift=0 (bypass shift, clamp [-128, 127])
      - post_b:    quant=0, relu=1, bias=1, shift=0 (acc+bias > INT32_MAX preserved by ReLU -> 0x7FFFFFFF; neg -> 0)
      - post_c:    quant=0, relu=0, bias=1, shift=0 (acc+bias < INT32_MIN -> 0x80000000; > INT32_MAX -> 0x7FFFFFFF)
    """
    # Use B = I_4 * 1 with non-zero entries across all 4 k positions? Better:
    # Let B be diagonal [1, 1, 1, 1] for Case A so acc[r][c] = A[r][c] directly,
    # and add bias per column so we can hit EVERY exact integer target cleanly!
    B_id = [
        [1, 0, 0, 0],
        [0, 1, 0, 0],
        [0, 0, 1, 0],
        [0, 0, 0, 1],
    ]

    # Case A: target sum = acc + bias:
    # col 0 (bias = 0):    [-3, +3, -1, +1]    -> s=1 gives [-1, +2, 0, +1]
    # col 1 (bias = -2):   [-5, -2,  0, +2]    -> A_col1 = [-3, 0, +2, +4] -> s=1 gives [-2, -1, 0, +1]
    # col 2 (bias = +200): [+254, +255, +300, +127] -> A_col2 = [+54, +55, +100, -73] -> s=1 gives [+127, +127(sat), +127(sat), +64]
    # col 3 (bias = -200): [-257, -259, -300, -128] -> A_col3 = [-57, -59, -100, +72] -> s=1 gives [-128, -128(sat), -128(sat), -64]
    A_a = [
        [ -3,  -3,   54,  -57],
        [  3,   0,   55,  -59],
        [ -1,   2,  100, -100],
        [  1,   4,  -73,   72],
    ]
    bias_a = [0, -2, 200, -200]
    golden_a = matmul_golden(A_a, B_id, bias_a, bias_en=1, relu_en=0, quant_en=1, shift_amt=1)
    golden_a_s0 = matmul_golden(A_a, B_id, bias_a, bias_en=1, relu_en=0, quant_en=1, shift_amt=0)

    # Verify exact critical outputs for Case A (s=1)
    assert golden_a[0] == 0xFFFFFFFF, f"(-3+1)>>>1 must be 0xFFFFFFFF, got {golden_a[0]:08X}"
    assert golden_a[4] == 0x00000002, f"(+3+1)>>>1 must be 0x00000002, got {golden_a[4]:08X}"
    assert golden_a[8] == 0x00000000, f"(-1+1)>>>1 must be 0x00000000, got {golden_a[8]:08X}"
    assert golden_a[2] == 0x0000007F, f"(+254+1)>>>1 must be 0x0000007F"
    assert golden_a[6] == 0x0000007F, f"(+255+1)>>>1 sat must be 0x0000007F"
    assert golden_a[3] == 0xFFFFFF80, f"(-257+1)>>>1 must be 0xFFFFFF80"
    assert golden_a[7] == 0xFFFFFF80, f"(-259+1)>>>1 sat must be 0xFFFFFF80"
    # Verify shift_amt=0 bypass
    assert golden_a_s0[0] == 0xFFFFFFFD, f"s=0 bypass -3 must be 0xFFFFFFFD"
    assert golden_a_s0[4] == 0x00000003, f"s=0 bypass +3 must be 0x00000003"
    assert golden_a_s0[2] == 0x0000007F, f"s=0 bypass +254 sat must be 0x0000007F"
    assert golden_a_s0[3] == 0xFFFFFF80, f"s=0 bypass -257 sat must be 0xFFFFFF80"

    save_dataset("post_a", A_a, B_id, bias_a, golden_a, extra_goldens={"s0_golden": golden_a_s0})

    # Case B: quant=0, relu=1, bias=1 -> test acc+bias > INT32_MAX (MUST preserve >INT32_MAX and clamp to 0x7FFFFFFF)
    # Use all 4 k active (B has 100 on diagonal + small cross terms)
    B_bc = [
        [100,  10,   0,   0],
        [  0, 100, -10,   0],
        [  0,   0, 100,  10],
        [ 10,   0,   0, 100],
    ]
    A_b = [
        [  50,   10,  -20,   30],  # col0 acc=+5300 > 0, col1 acc=+1500, col2 acc=-2100, col3 acc=+2800
        [ -50,  -10,   20,  -30],  # col0 acc=-5300 < 0, col1 acc=-1500, col2 acc=+2100, col3 acc=-2800
        [   1,    0,    0,    0],  # col0 acc=+100 > 0,  col1 acc=+10,   col2 acc=0,     col3 acc=0
        [-100,  -50,  -50,  -50],  # all negative acc
    ]
    bias_b = [INT32_MAX, INT32_MAX - 100, -500, 0]
    golden_b = matmul_golden(A_b, B_bc, bias_b, bias_en=1, relu_en=1, quant_en=0, shift_amt=0)
    # Row 0 Col 0: acc=5300 + INT32_MAX > INT32_MAX -> ReLU preserves -> clamp 0x7FFFFFFF
    assert golden_b[0] == 0x7FFFFFFF
    # Row 0 Col 1: acc=1500 + (INT32_MAX - 100) > INT32_MAX -> 0x7FFFFFFF
    assert golden_b[1] == 0x7FFFFFFF
    # Row 0 Col 2: acc=-2100 + (-500) < 0 -> ReLU gives 0
    assert golden_b[2] == 0x00000000
    # Row 1 Col 3: acc=-2800 + 0 < 0 -> ReLU gives 0
    assert golden_b[7] == 0x00000000
    # Row 1 Col 0: acc=-5300 + INT32_MAX = 2147478347 (in-range positive)
    assert golden_b[4] == (INT32_MAX - 5300)
    save_dataset("post_b", A_b, B_bc, bias_b, golden_b)

    # Case C: quant=0, relu=0, bias=1 -> negative overflow < INT32_MIN -> 0x80000000
    bias_c = [INT32_MIN, INT32_MIN + 100, INT32_MAX, 0]
    golden_c = matmul_golden(A_b, B_bc, bias_c, bias_en=1, relu_en=0, quant_en=0, shift_amt=0)
    # Row 1 Col 0: acc=-5300 + INT32_MIN < INT32_MIN -> clamp 0x80000000
    assert golden_c[4] == 0x80000000
    # Row 3 Col 0: acc=-10500 + INT32_MIN < INT32_MIN -> clamp 0x80000000
    assert golden_c[12] == 0x80000000
    # Row 3 Col 1: acc=-6000 + (INT32_MIN + 100) < INT32_MIN -> clamp 0x80000000
    assert golden_c[13] == 0x80000000
    # Row 0 Col 0: acc=+5300 + INT32_MIN = in-range negative (not saturated)
    assert golden_c[0] == ((INT32_MIN + 5300) & 0xFFFFFFFF)
    # Row 1 Col 2: acc=+2100 + INT32_MAX > INT32_MAX -> clamp 0x7FFFFFFF
    assert golden_c[6] == 0x7FFFFFFF
    save_dataset("post_c", A_b, B_bc, bias_c, golden_c)


def gen_sparse_pulses():
    """Separated sparse k=0 and k=7 pulses (M=4, N=4, K=8) for 16-PE skew/drain verification."""
    a_vals_0 = [-113, 47, -29, 97]
    b_vals_0 = [53, -89, 127, -61]
    A0 = [[a_vals_0[r] if k == 0 else 0 for k in range(8)] for r in range(4)]
    B0 = [[b_vals_0[c] if k == 0 else 0 for c in range(4)] for k in range(8)]
    bias0 = [0, 0, 0, 0]
    g0 = matmul_golden(A0, B0, bias0, bias_en=0, relu_en=0, quant_en=0, shift_amt=0)
    assert len(set(g0)) == 16 and all(v != 0 for v in g0)
    save_dataset("pulse_k0", A0, B0, bias0, g0)

    a_vals_7 = [83, -128, 37, -71]
    b_vals_7 = [-43, 109, -19, 113]
    A7 = [[a_vals_7[r] if k == 7 else 0 for k in range(8)] for r in range(4)]
    B7 = [[b_vals_7[c] if k == 7 else 0 for c in range(4)] for k in range(8)]
    g7 = matmul_golden(A7, B7, bias0, bias_en=0, relu_en=0, quant_en=0, shift_amt=0)
    assert len(set(g7)) == 16 and all(v != 0 for v in g7)
    save_dataset("pulse_klast", A7, B7, bias0, g7)


def gen_negative_files(basic_golden_raw):
    """Generate intentionally corrupted .hex files in sim/vectors/neg/."""
    os.makedirs(NEG_DIR, exist_ok=True)

    # 1. Fewer lines than expected (6 lines when TB expects 8)
    with open(os.path.join(NEG_DIR, "bad_short_lines.hex"), "w", encoding="ascii", newline="\n") as f:
        for i in range(6):
            f.write(f"{0x11110000 + i:08X}\n")

    # 2. Long line (9 hex chars on line 3)
    with open(os.path.join(NEG_DIR, "bad_long_line.hex"), "w", encoding="ascii", newline="\n") as f:
        f.write("01234567\n")
        f.write("89ABCDEF\n")
        f.write("012345678\n")
        for i in range(5):
            f.write(f"{i:08X}\n")

    # 3. Illegal hex char 'G' on line 2
    with open(os.path.join(NEG_DIR, "bad_char.hex"), "w", encoding="ascii", newline="\n") as f:
        f.write("01234567\n")
        f.write("1234567G\n")
        for i in range(6):
            f.write(f"{i:08X}\n")

    # 4. Short line width (7 hex chars on line 2)
    with open(os.path.join(NEG_DIR, "bad_short_width.hex"), "w", encoding="ascii", newline="\n") as f:
        f.write("01234567\n")
        f.write("1234567\n")
        for i in range(6):
            f.write(f"{i:08X}\n")

    # 5. Extra trailing line (9 lines when TB expects 8)
    with open(os.path.join(NEG_DIR, "bad_extra_lines.hex"), "w", encoding="ascii", newline="\n") as f:
        for i in range(9):
            f.write(f"{0x22220000 + i:08X}\n")

    # 6. Missing trailing newline at EOF (line 8 has no LF)
    with open(os.path.join(NEG_DIR, "bad_no_eof_nl.hex"), "w", encoding="ascii", newline="\n") as f:
        for i in range(7):
            f.write(f"{0x33330000 + i:08X}\n")
        f.write("33330007")

    # 7. Empty line (line 3 is empty)
    with open(os.path.join(NEG_DIR, "bad_empty_line.hex"), "w", encoding="ascii", newline="\n") as f:
        f.write("01234567\n")
        f.write("89ABCDEF\n")
        f.write("\n")
        for i in range(5):
            f.write(f"{i:08X}\n")

    # 8. Golden mismatch (1 bit flipped in word index 7 of basic_4x4_k8_golden)
    bad_g = list(basic_golden_raw)
    bad_g[7] = (bad_g[7] ^ 0x00000001) & 0xFFFFFFFF
    write_hex(os.path.join(NEG_DIR, "bad_golden_4x4_k8.hex"), bad_g)


def main():
    os.makedirs(VEC_DIR, exist_ok=True)
    os.makedirs(NEG_DIR, exist_ok=True)
    rng = random.Random(20261223)

    basic_golden = gen_basic_4x4_k8()
    gen_sweep_18pt(rng)
    gen_k5(rng)
    gen_tile_8x8_k8(rng)
    gen_max_64x64_k64(rng)
    gen_post_corners()
    gen_sparse_pulses()
    gen_negative_files(basic_golden)

    # Self-verify all positive .hex files have strictly 8 uppercase hex chars + LF
    pos_files = sorted(f for f in os.listdir(VEC_DIR) if f.endswith(".hex"))
    hex_chars = set("0123456789ABCDEF")
    for fname in pos_files:
        fpath = os.path.join(VEC_DIR, fname)
        raw = open(fpath, "rb").read()
        assert b"\r" not in raw, f"CR found in {fname}"
        assert raw.endswith(b"\n"), f"Missing trailing LF in {fname}"
        lines = raw.decode("ascii").split("\n")[:-1]
        assert len(lines) > 0, f"Empty file {fname}"
        for idx, line in enumerate(lines, 1):
            assert len(line) == 8 and all(c in hex_chars for c in line), (
                f"Invalid W=8 line in {fname}:{idx}: {line!r}"
            )
    neg_files = sorted(f for f in os.listdir(NEG_DIR) if f.endswith(".hex"))
    print(f"Generated {len(pos_files)} positive .hex files and {len(neg_files)} negative .hex files in {VEC_DIR}")


if __name__ == "__main__":
    main()
