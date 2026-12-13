"""Design the 32 kHz -> 16 kHz halfband decimation filter used by
examples/usb_microphone_array/decimator.c and print its C coefficient table.

Usage: python tools/design_decimator.py

The INMP441's own decimation filter cuts off at ~0.42 fs. Capturing at 32 kHz
moves that edge to ~13.5 kHz, so this filter decides the 16 kHz output band:
flat to 7.4 kHz, and >= 60 dB down from 8.6 kHz, so nothing aliases into 0-7.4 kHz.
"""

import numpy as np
from scipy.signal import freqz, remez

FS = 32000
PASS_HZ = 7400          # halfband: stopband starts at FS/2 - PASS_HZ = 8600 Hz
HALF_LEN = 26           # 2*HALF_LEN non-zero side taps -> 4*HALF_LEN-1 = 103 taps
Q = 14                  # coefficient fraction bits


def design():
    g = remez(2 * HALF_LEN, [0, 2 * PASS_HZ], [1], fs=FS)
    taps = 4 * HALF_LEN - 1
    h = np.zeros(taps)
    h[0::2] = g / 2
    h[taps // 2] = 0.5
    q = np.round(h * 2**Q).astype(int)
    q[taps // 2] = 2 ** (Q - 1)
    return q


def main():
    q = design()
    taps = len(q)
    w, H = freqz(q / 2**Q, worN=32768, fs=FS)
    db = 20 * np.log10(np.abs(H) + 1e-12)
    at = lambda f: db[np.argmin(np.abs(w - f))]
    print(f"// {taps} taps, Q{Q}. Passband 0-{PASS_HZ} Hz ripple "
          f"{db[w <= PASS_HZ].min():+.3f}/{db[w <= PASS_HZ].max():+.3f} dB, "
          f"stopband >= {FS // 2 - PASS_HZ} Hz {db[w >= FS / 2 - PASS_HZ].max():.1f} dB.")
    print(f"// 7.0 kHz {at(7000):+.2f} dB, 7.7 kHz {at(7700):+.2f} dB, 8.0 kHz {at(8000):+.2f} dB.")
    print(f"// sum|h| = {np.abs(q).sum()} (Q{Q}); worst-case accumulator = sum|h| * 2^16.")
    pairs = q[0:taps // 2:2]
    print("static const int32_t decimator_pair_coeffs[DECIMATOR_PAIRS] = {")
    for i in range(0, len(pairs), 8):
        print("    " + ", ".join(f"{c:6d}" for c in pairs[i:i + 8]) + ",")
    print("};")


if __name__ == "__main__":
    main()
