"""Evaluate v2: for each movement, does moving in the forward direction (rate>0)
recruit the anatomically-expected agonists? We report the RATE-INDUCED change
d = cell[level, rate=+2] - cell[level, rate=0] at a mid-high level, its top
recruited channels, and whether the expected agonists lead it."""
import json
import numpy as np

data = json.load(open('tools/inverse_targets_export/biomech_inverse_targets.json'))
ch = data["channels"]; ci = {n: i for i, n in enumerate(ch)}
levels = data["levels"]; rates = data["rates"]
Lidx = levels.index(0.75); R0 = rates.index(0.0); Rp = rates.index(2.0)

EXPECTED = {
    "thumb_flex": ["FPL", "OP"], "thumb_ext": ["EPL", "EPB", "APL"],
    "index_flex": ["FDS2", "FDP2"], "index_ext": ["EDC2", "EIP"],
    "middle_flex": ["FDS3", "FDP3"], "middle_ext": ["EDC3"],
    "ring_flex": ["FDS4", "FDP4"], "ring_ext": ["EDC4"],
    "little_flex": ["FDS5", "FDP5"], "little_ext": ["EDC5", "EDM"],
    "wrist_flex": ["FCR", "FCU", "PL"], "wrist_ext": ["ECRL", "ECRB", "ECU"],
    "wrist_radial": ["FCR", "ECRL", "ECRB"], "wrist_ulnar": ["FCU", "ECU"],
}

npass = 0
for mv in sorted(data["movements"]):
    grid = np.array(data["movements"][mv])  # [level][rate][channel]
    d = grid[Lidx, Rp] - grid[Lidx, R0]     # rate-induced recruitment
    up = sorted(range(len(ch)), key=lambda i: -d[i])[:5]
    exp = EXPECTED[mv]
    exp_d = {e: round(float(d[ci[e]]), 3) for e in exp if e in ci}
    # PASS if an expected agonist is among the top-4 recruited and rises > 0.03
    top4 = set(up[:4])
    hit = any((ci[e] in top4 and d[ci[e]] > 0.03) for e in exp if e in ci)
    npass += hit
    print(f"{mv:13} {'PASS' if hit else 'FAIL'}  expected {exp} -> {exp_d}")
    print(f"    top recruited (rate 0->+2): " +
          ", ".join(f"{ch[i]}={d[i]:+.3f}" for i in up if d[i] > 1e-3))
print(f"\n{npass}/14 movements recruit an expected agonist in the top-4 rate response")
