#!/usr/bin/env python3
"""Randomness quality report for binary random data (phase 5).

    python analyze_random.py random.bin                # full report
    python analyze_random.py random.bin --nist-seqs 20 # fewer NIST sequences (faster)
    python analyze_random.py --selftest                # check the NIST implementation

Sections:
  [A] ent-equivalent metrics (entropy, chi-square, mean, Monte Carlo pi, serial correlation)
  [B] stuck values / fixed patterns (runs of identical bytes, 0x00 / 0xFF, duplicated
      blocks, 4-byte birthday collisions, autocorrelation scan for periodicity)
  [C] NIST SP 800-22 rev1a subset on 1,000,000-bit sequences, judged with the NIST
      proportion and p-value uniformity criteria

Requires numpy and scipy.
"""
from __future__ import annotations

import argparse
import math
import sys
import time

import numpy as np
from scipy import special, stats

ALPHA = 0.01
NIST_SEQ_BITS = 1_000_000
POPCOUNT8 = np.unpackbits(np.arange(256, dtype=np.uint8)[:, None], axis=1).sum(axis=1)


# ============================================================================
# [A] ent-equivalent metrics
# ============================================================================

def ent_metrics(d: np.ndarray) -> dict:
    n = d.size
    counts = np.bincount(d, minlength=256).astype(np.float64)
    p = counts[counts > 0] / n
    expected = n / 256
    chi2 = float(((counts - expected) ** 2 / expected).sum())

    # Monte Carlo pi exactly as ent: 6 bytes -> 24-bit x, 24-bit y
    m = n // 6
    six = d[: m * 6].reshape(m, 6).astype(np.float64)
    x = six[:, 0] * 65536 + six[:, 1] * 256 + six[:, 2]
    y = six[:, 3] * 65536 + six[:, 4] * 256 + six[:, 5]
    r = 256.0 ** 3 - 1
    pi_est = 4.0 * float(((x * x + y * y) <= r * r).sum()) / m

    # Serial correlation coefficient (lag 1, cyclic) as ent
    a = d.astype(np.float64)
    s1, s2 = a.sum(), (a * a).sum()
    sab = float((a * np.roll(a, -1)).sum())
    scc = (n * sab - s1 * s1) / (n * s2 - s1 * s1)

    ones = float((counts * POPCOUNT8).sum())
    return {
        "bytes": n,
        "entropy": float(-(p * np.log2(p)).sum()),
        "chi2": chi2,
        "chi2_p": float(stats.chi2.sf(chi2, 255)),
        "mean": float(a.mean()),
        "pi": pi_est,
        "pi_err_pct": abs(pi_est - math.pi) / math.pi * 100,
        "scc": scc,
        "ones_ratio": ones / (8 * n),
        "min_count": int(counts.min()),
        "max_count": int(counts.max()),
    }


def print_ent(m: dict) -> None:
    print("[A] ent-equivalent metrics")
    print(f"  size                 : {m['bytes']:,} bytes")
    print(f"  entropy              : {m['entropy']:.6f} bits/byte (ideal 8)")
    print(f"  chi-square (255 df)  : {m['chi2']:.2f}, p = {m['chi2_p']:.4f} "
          f"(suspect if p < 0.01 or p > 0.99)")
    print(f"  byte counts min/max  : {m['min_count']:,} / {m['max_count']:,} "
          f"(expected {m['bytes'] / 256:,.0f})")
    print(f"  arithmetic mean      : {m['mean']:.4f} (ideal 127.5)")
    print(f"  ones ratio (bits)    : {m['ones_ratio']:.6f} (ideal 0.5)")
    print(f"  Monte Carlo pi       : {m['pi']:.6f} (error {m['pi_err_pct']:.3f} %)")
    print(f"  serial correlation   : {m['scc']:+.6f} (ideal 0)")


# ============================================================================
# [B] stuck values / fixed patterns
# ============================================================================

def longest_identical_run(d: np.ndarray) -> tuple[int, int, int]:
    """(length, value, offset) of the longest run of identical consecutive bytes."""
    change = np.flatnonzero(d[1:] != d[:-1])
    starts = np.concatenate(([0], change + 1))
    ends = np.concatenate((change + 1, [d.size]))
    lens = ends - starts
    i = int(lens.argmax())
    return int(lens[i]), int(d[starts[i]]), int(starts[i])


def longest_value_run(d: np.ndarray, value: int) -> int:
    mask = np.concatenate(([False], d == value, [False])).astype(np.int8)
    edges = np.flatnonzero(np.diff(mask))
    if edges.size == 0:
        return 0
    return int((edges[1::2] - edges[0::2]).max())


def duplicate_blocks(d: np.ndarray, size: int) -> tuple[int, int]:
    """(number of aligned blocks, number of block values that occur more than once)."""
    m = d.size // size
    v = np.ascontiguousarray(d[: m * size]).view(np.dtype((np.void, size)))
    _, counts = np.unique(v, return_counts=True)
    return m, int((counts > 1).sum())


def birthday_4byte(d: np.ndarray) -> dict:
    """Collisions among aligned 32-bit words vs. the Poisson expectation."""
    m = d.size // 4
    w = np.ascontiguousarray(d[: m * 4]).view("<u4")
    collisions = m - np.unique(w).size
    lam = m * (m - 1) / 2 / 2.0 ** 32
    lo = stats.poisson.cdf(collisions, lam)
    hi = stats.poisson.sf(collisions - 1, lam)
    return {"words": m, "collisions": collisions, "expected": lam,
            "p": float(min(1.0, 2 * min(lo, hi)))}


def autocorr_scan(d: np.ndarray, max_lag: int = 8192, n_use: int = 1 << 24) -> dict:
    # Use as much data as memory reasonably allows (16 MB -> ~1 GB peak for the FFT):
    # more data gives more power and makes a real periodic correlation stand out,
    # while chance extremes do not grow.
    x = d[:n_use].astype(np.float64)
    x -= x.mean()
    n = x.size
    nfft = 1 << int(math.ceil(math.log2(2 * n)))
    f = np.fft.rfft(x, nfft)
    ac = np.fft.irfft(f * np.conj(f), nfft)[: max_lag + 1]
    r = ac[1:] / ac[0]
    z = r * math.sqrt(n)
    k = int(np.abs(z).argmax())
    zmax = float(abs(z[k]))
    p_bonf = min(1.0, max_lag * 2 * stats.norm.sf(zmax))
    picks = {lag: float(z[lag - 1]) for lag in (1, 2, 4, 8, 16, 32, 64, 4096) if lag <= max_lag}
    return {"n": n, "max_lag": max_lag, "worst_lag": k + 1, "worst_z": float(z[k]),
            "p_bonferroni": p_bonf, "picks": picks}


def run_patterns(d: np.ndarray) -> bool:
    print("[B] stuck values / fixed patterns")
    n = d.size
    ok = True

    run_len, run_val, run_off = longest_identical_run(d)
    p_run = min(1.0, n * 256.0 ** -(run_len - 1))
    flag = p_run < 1e-4
    ok &= not flag
    print(f"  longest identical-byte run : {run_len} x 0x{run_val:02X} at offset {run_off:,} "
          f"(P(run >= {run_len}) ~ {p_run:.3g}) {'NG' if flag else 'OK'}")

    for v in (0x00, 0xFF):
        cnt = int((d == v).sum())
        lr = longest_value_run(d, v)
        p_lr = min(1.0, n * 256.0 ** -lr) if lr else 1.0
        flag = p_lr < 1e-4
        ok &= not flag
        print(f"  0x{v:02X}: count {cnt:,} (expected {n / 256:,.0f}), longest run {lr} "
              f"(P ~ {p_lr:.3g}) {'NG' if flag else 'OK'}")

    for size, label in ((32, "32-byte blocks (one TPM2_GetRandom output)"),
                        (16, "16-byte blocks"), (8, "8-byte blocks")):
        m, dup = duplicate_blocks(d, size)
        ok &= dup == 0
        print(f"  duplicated {label:43s}: {dup} of {m:,} {'OK' if dup == 0 else 'NG'}")

    b = birthday_4byte(d)
    flag = b["p"] < ALPHA
    ok &= not flag
    print(f"  4-byte birthday collisions : {b['collisions']:,} (expected {b['expected']:.1f}), "
          f"p = {b['p']:.4f} {'NG' if flag else 'OK'}")

    a = autocorr_scan(d)
    flag = a["p_bonferroni"] < ALPHA
    ok &= not flag
    print(f"  autocorrelation lags 1..{a['max_lag']} on first {a['n']:,} bytes: worst lag "
          f"{a['worst_lag']} z = {a['worst_z']:+.2f}, Bonferroni p = {a['p_bonferroni']:.3f} "
          f"{'NG' if flag else 'OK'}")
    print("    z at selected lags: " +
          ", ".join(f"{lag}:{z:+.2f}" for lag, z in a["picks"].items()))
    return ok


# ============================================================================
# [C] NIST SP 800-22 rev1a subset (bit arrays of 0/1, dtype uint8)
# ============================================================================

def t_frequency(e: np.ndarray) -> float:
    n = e.size
    s = 2 * int(e.sum()) - n
    return float(special.erfc(abs(s) / math.sqrt(n) / math.sqrt(2)))


def t_block_frequency(e: np.ndarray, M: int = 128) -> float:
    N = e.size // M
    pi = e[: N * M].reshape(N, M).mean(axis=1)
    chi = 4.0 * M * float(((pi - 0.5) ** 2).sum())
    return float(special.gammaincc(N / 2, chi / 2))


def _cdiv(a: int, b: int) -> int:
    """C integer division (truncation toward zero), as in the NIST STS reference code."""
    q = abs(a) // abs(b)
    return q if (a >= 0) == (b >= 0) else -q


def t_cusum(e: np.ndarray, reverse: bool = False) -> float:
    x = 2 * e.astype(np.int64) - 1
    if reverse:
        x = x[::-1]
    n = x.size
    z = int(np.abs(np.cumsum(x)).max())
    sq = math.sqrt(n)
    # Summation limits use C integer division like the STS code; this reproduces
    # the spec example (2.13.8, P = 0.4116588). The spec text writes floor(), which
    # differs only by negligible tail terms for realistic n.
    k1 = np.arange(_cdiv(_cdiv(-n, z) + 1, 4), _cdiv(_cdiv(n, z) - 1, 4) + 1)
    k2 = np.arange(_cdiv(_cdiv(-n, z) - 3, 4), _cdiv(_cdiv(n, z) - 1, 4) + 1)
    phi = stats.norm.cdf
    s1 = float((phi((4 * k1 + 1) * z / sq) - phi((4 * k1 - 1) * z / sq)).sum())
    s2 = float((phi((4 * k2 + 3) * z / sq) - phi((4 * k2 + 1) * z / sq)).sum())
    return 1.0 - s1 + s2


def t_runs(e: np.ndarray) -> float:
    n = e.size
    pi = float(e.mean())
    if abs(pi - 0.5) >= 2 / math.sqrt(n):
        return 0.0
    v = 1 + int((e[1:] != e[:-1]).sum())
    return float(special.erfc(abs(v - 2 * n * pi * (1 - pi)) /
                              (2 * math.sqrt(2 * n) * pi * (1 - pi))))


def _longest_ones(row: np.ndarray) -> int:
    z = np.flatnonzero(np.concatenate(([0], row, [0])) == 0)
    return int((np.diff(z) - 1).max())


def t_longest_run(e: np.ndarray) -> float:
    n = e.size
    if n < 6272:
        M, lo, pis = 8, 1, [0.2148, 0.3672, 0.2305, 0.2266]
    elif n < 750000:
        M, lo, pis = 128, 4, [0.1174, 0.2430, 0.2493, 0.1752, 0.1027, 0.1124]
    else:
        M, lo, pis = 10000, 10, [0.0882, 0.2092, 0.2483, 0.1933, 0.1208, 0.0675, 0.0727]
    K = len(pis) - 1
    N = n // M
    blocks = e[: N * M].reshape(N, M)
    v = np.zeros(K + 1)
    for row in blocks:
        v[min(max(_longest_ones(row), lo), lo + K) - lo] += 1
    exp = N * np.array(pis)
    chi = float(((v - exp) ** 2 / exp).sum())
    return float(special.gammaincc(K / 2, chi / 2))


def _gf2_ranks(mats: np.ndarray) -> np.ndarray:
    """Ranks over GF(2) of N 32x32 matrices given as (N, 32) uint32 row words."""
    A = mats.astype(np.uint64).copy()
    N = A.shape[0]
    rank = np.zeros(N, dtype=np.int64)
    rows = np.arange(32)[None, :]
    for col in range(32):
        bit = np.uint64(1 << (31 - col))
        has = (A & bit) != 0
        cand = has & (rows >= rank[:, None])
        sel = np.flatnonzero(cand.any(axis=1))
        if sel.size == 0:
            continue
        piv = cand[sel].argmax(axis=1)
        r = rank[sel]
        tmp = A[sel, r].copy()
        A[sel, r] = A[sel, piv]
        A[sel, piv] = tmp
        prow = A[sel, r]
        mask = (A[sel] & bit) != 0
        mask[np.arange(sel.size), r] = False
        A[sel] ^= np.where(mask, prow[:, None], np.uint64(0))
        rank[sel] += 1
    return rank


def _rank_probability(r: int, m: int = 32, q: int = 32) -> float:
    """Exact probability that a random m x q GF(2) matrix has rank r (as in STS)."""
    p = 2.0 ** (r * (q + m - r) - m * q)
    for i in range(r):
        p *= (1 - 2.0 ** (i - q)) * (1 - 2.0 ** (i - m)) / (1 - 2.0 ** (i - r))
    return p


def t_rank(e: np.ndarray) -> float:
    N = e.size // 1024
    bits = e[: N * 1024].reshape(N * 32, 32)
    words = np.packbits(bits, axis=1).view(">u4").reshape(N, 32)
    rk = _gf2_ranks(words)
    f32, f31 = int((rk == 32).sum()), int((rk == 31).sum())
    rest = N - f32 - f31
    # The spec text rounds these to 0.2888 / 0.5776 / 0.1336; STS uses exact values.
    p32, p31 = _rank_probability(32), _rank_probability(31)
    prest = 1 - p32 - p31
    chi = ((f32 - p32 * N) ** 2 / (p32 * N) + (f31 - p31 * N) ** 2 / (p31 * N)
           + (rest - prest * N) ** 2 / (prest * N))
    return float(math.exp(-chi / 2))


def t_dft(e: np.ndarray) -> float:
    n = e.size
    x = 2.0 * e - 1
    s = np.abs(np.fft.fft(x))[: n // 2]
    t = math.sqrt(math.log(1 / 0.05) * n)
    n0 = 0.95 * n / 2
    n1 = float((s < t).sum())
    d = (n1 - n0) / math.sqrt(n * 0.95 * 0.05 / 4)
    return float(special.erfc(abs(d) / math.sqrt(2)))


def _pattern_counts(e: np.ndarray, m: int) -> np.ndarray:
    """Counts of all overlapping m-bit patterns with cyclic wrap-around."""
    n = e.size
    aug = np.concatenate((e, e[: m - 1])).astype(np.int64)
    v = np.zeros(n, dtype=np.int64)
    for j in range(m):
        v = (v << 1) | aug[j: j + n]
    return np.bincount(v, minlength=1 << m)


def t_approximate_entropy(e: np.ndarray, m: int = 10) -> float:
    n = e.size

    def phi(mm: int) -> float:
        if mm == 0:
            return 0.0
        c = _pattern_counts(e, mm) / n
        c = c[c > 0]
        return float((c * np.log(c)).sum())

    apen = phi(m) - phi(m + 1)
    chi = 2.0 * n * (math.log(2) - apen)
    return float(special.gammaincc(2 ** (m - 1), chi / 2))


def t_serial(e: np.ndarray, m: int = 16) -> tuple[float, float]:
    n = e.size

    def psi2(mm: int) -> float:
        if mm <= 0:
            return 0.0
        c = _pattern_counts(e, mm).astype(np.float64)
        return float((2.0 ** mm / n) * (c * c).sum() - n)

    p0, p1, p2 = psi2(m), psi2(m - 1), psi2(m - 2)
    d1 = p0 - p1
    d2 = p0 - 2 * p1 + p2
    return (float(special.gammaincc(2 ** (m - 2), d1 / 2)),
            float(special.gammaincc(2 ** (m - 3), d2 / 2)))


UNIVERSAL_TABLE = {  # L: (expected value, variance)
    2: (1.5374383, 1.338), 3: (2.4016068, 1.901), 4: (3.3112247, 2.358),
    5: (4.2534266, 2.705), 6: (5.2177052, 2.954), 7: (6.1962507, 3.125),
    8: (7.1836656, 3.238), 9: (8.1764248, 3.311), 10: (9.1723243, 3.356),
}


def _universal_params(n: int) -> tuple[int, int]:
    L = 7 if n >= 904960 else 6 if n >= 387840 else 5
    return L, 10 * 2 ** L


def _universal_fn(e: np.ndarray, L: int, Q: int) -> tuple[float, int]:
    """Maurer's statistic f_n and the number of test blocks K."""
    n = e.size
    K = n // L - Q
    nb = Q + K
    blocks = e[: nb * L].reshape(nb, L).astype(np.int64)
    v = (blocks * (1 << np.arange(L - 1, -1, -1))).sum(axis=1)
    idx = np.arange(1, nb + 1)
    order = np.lexsort((idx, v))
    sv, si = v[order], idx[order]
    prev = np.zeros(nb, dtype=np.int64)
    same = np.concatenate(([False], sv[1:] == sv[:-1]))
    prev_sorted = np.where(same, np.concatenate(([0], si[:-1])), 0)
    prev[order] = prev_sorted
    test = slice(Q, nb)
    return float(np.log2(idx[test] - prev[test]).sum()) / K, K


def t_universal(e: np.ndarray) -> float:
    L, Q = _universal_params(e.size)
    fn, K = _universal_fn(e, L, Q)
    expected, variance = UNIVERSAL_TABLE[L]
    c = 0.7 - 0.8 / L + (4 + 32 / L) * K ** (-3 / L) / 15
    sigma = c * math.sqrt(variance / K)
    return float(special.erfc(abs(fn - expected) / (math.sqrt(2) * sigma)))


def nist_all(e: np.ndarray) -> dict[str, float]:
    s1, s2 = t_serial(e)
    return {
        "Frequency": t_frequency(e),
        "BlockFrequency": t_block_frequency(e),
        "CumulativeSums(fwd)": t_cusum(e),
        "CumulativeSums(rev)": t_cusum(e, reverse=True),
        "Runs": t_runs(e),
        "LongestRun": t_longest_run(e),
        "Rank": t_rank(e),
        "FFT": t_dft(e),
        "ApproximateEntropy": t_approximate_entropy(e),
        "Serial(1)": s1,
        "Serial(2)": s2,
        "Universal": t_universal(e),
    }


def run_nist(d: np.ndarray, nseq: int) -> bool:
    seq_bytes = NIST_SEQ_BITS // 8
    avail = d.size // seq_bytes
    nseq = min(nseq, avail)
    print(f"[C] NIST SP 800-22 subset: {nseq} sequences x {NIST_SEQ_BITS:,} bits, alpha = {ALPHA}")
    if nseq < 10:
        print("  not enough data (need >= 10 sequences of 125,000 bytes)")
        return False
    results: dict[str, list[float]] = {}
    t0 = time.monotonic()
    for i in range(nseq):
        e = np.unpackbits(d[i * seq_bytes: (i + 1) * seq_bytes])
        for name, p in nist_all(e).items():
            results.setdefault(name, []).append(p)
        print(f"\r  running... {i + 1}/{nseq} ({time.monotonic() - t0:.0f} s)",
              end="", file=sys.stderr, flush=True)
    print(file=sys.stderr)

    # NIST criteria: proportion within p^ +- 3 sqrt(p^(1-p^)/m), uniformity P-value_T >= 0.0001
    phat = 1 - ALPHA
    min_prop = phat - 3 * math.sqrt(phat * ALPHA / nseq)
    ok_all = True
    print(f"  {'test':22s} {'pass':>9s} {'P-value_T':>10s}  result   "
          f"(min pass proportion {min_prop:.4f})")
    for name, ps in results.items():
        arr = np.array(ps)
        passed = int((arr >= ALPHA).sum())
        hist = np.histogram(arr, bins=10, range=(0, 1))[0]
        exp = nseq / 10
        chi = float(((hist - exp) ** 2 / exp).sum())
        p_t = float(special.gammaincc(9 / 2, chi / 2))
        ok = passed / nseq >= min_prop and p_t >= 0.0001
        ok_all &= ok
        print(f"  {name:22s} {passed:4d}/{nseq:<4d} {p_t:10.4f}  {'PASS' if ok else 'FAIL'}")
    return ok_all


# ============================================================================
# self test against NIST SP 800-22 rev1a worked examples
# ============================================================================

def bits(s: str) -> np.ndarray:
    return np.array([int(c) for c in s], dtype=np.uint8)


def e_expansion_bits(nbits: int) -> np.ndarray:
    """First nbits of the binary expansion of e ("10.10110111111..."), as in NIST data.e."""
    def bs(a: int, b: int) -> tuple[int, int]:
        if b - a == 1:
            return 1, b
        m = (a + b) // 2
        pa, qa = bs(a, m)
        pb, qb = bs(m, b)
        return pa * qb + pb, qa * qb

    terms = 2
    while math.lgamma(terms + 1) / math.log(2) < nbits + 64:
        terms *= 2
    p, q = bs(0, terms)
    frac_bits = nbits - 2
    value = ((q + p) << frac_bits) // q  # floor(e * 2^frac_bits)
    s = bin(value)[2:]
    return bits(s[:nbits])


def selftest() -> bool:
    ok = True

    def check(name: str, got: float, want: float, tol: float = 2e-6) -> None:
        nonlocal ok
        good = abs(got - want) <= tol
        ok &= good
        print(f"  [{'PASS' if good else 'FAIL'}] {name:38s} got {got:.6f} want {want:.6f}")

    print("Self test 1: worked examples in NIST SP 800-22 rev1a section 2")
    check("Frequency (2.1.8)", t_frequency(bits("1011010101")), 0.527089)
    check("BlockFrequency M=3 (2.2.8)", t_block_frequency(bits("0110011010"), 3), 0.801252)
    check("Runs (2.3.8)", t_runs(bits("1001101011")), 0.147232)
    check("ApproximateEntropy m=3 (2.12.8)", t_approximate_entropy(bits("0100110101"), 3), 0.261961)
    s1, s2 = t_serial(bits("0011011101"), 3)
    check("Serial m=3 P1 (2.11.8)", s1, 0.808792)
    check("Serial m=3 P2 (2.11.8)", s2, 0.670320)
    check("CumulativeSums fwd (2.13.8)", t_cusum(bits("1011010111")), 0.4116588)
    # The 2.9.8 example evaluates P with sigma = sqrt(variance) instead of the
    # c*sqrt(variance/K) defined in 2.9.4, so check f_n and reproduce its P that way.
    fn, _ = _universal_fn(bits("01011010011101010111"), 2, 4)
    check("Universal L=2 Q=4 f_n (2.9.8)", fn, 1.1949875, 1e-7)
    check("Universal L=2 Q=4 P, example's sigma",
          float(special.erfc(abs(fn - 1.5374383) / math.sqrt(2 * 1.338))), 0.767189)

    print("Self test 2: first 1,000,000 bits of e (NIST data.e, SP 800-22 appendix B)")
    t0 = time.monotonic()
    e = e_expansion_bits(1_000_000)
    print(f"  (generated e in {time.monotonic() - t0:.1f} s, head {''.join(map(str, e[:16]))})")
    check("Frequency", t_frequency(e), 0.953749)
    check("BlockFrequency M=128", t_block_frequency(e), 0.211072)
    check("CumulativeSums fwd", t_cusum(e), 0.669887)
    check("CumulativeSums rev", t_cusum(e, reverse=True), 0.724266)
    check("Runs", t_runs(e), 0.561917)
    check("LongestRun", t_longest_run(e), 0.718945)
    check("Rank", t_rank(e), 0.306156)
    check("FFT", t_dft(e), 0.847187)
    check("Universal", t_universal(e), 0.282568)
    check("ApproximateEntropy m=10", t_approximate_entropy(e), 0.700073)
    s1, _ = t_serial(e, 16)  # appendix B lists only the first serial P-value
    check("Serial m=16 P1", s1, 0.766182)
    print(f"Self test: {'PASS' if ok else 'FAIL'}")
    return ok


# ============================================================================

def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("file", nargs="?", help="binary file with random bytes")
    ap.add_argument("--nist-seqs", type=int, default=100,
                    help="number of 1,000,000-bit sequences for [C] (default 100)")
    ap.add_argument("--selftest", action="store_true",
                    help="verify the NIST implementation against the spec examples")
    args = ap.parse_args()

    if args.selftest:
        return 0 if selftest() else 1
    if not args.file:
        ap.error("file is required unless --selftest is given")

    d = np.fromfile(args.file, dtype=np.uint8)
    print(f"=== Randomness report: {args.file} ===")
    print_ent(ent_metrics(d))
    ok_b = run_patterns(d)
    ok_c = run_nist(d, args.nist_seqs)
    print(f"=== Overall: patterns {'OK' if ok_b else 'NG'}, NIST {'PASS' if ok_c else 'FAIL'} ===")
    return 0 if (ok_b and ok_c) else 1


if __name__ == "__main__":
    sys.exit(main())
