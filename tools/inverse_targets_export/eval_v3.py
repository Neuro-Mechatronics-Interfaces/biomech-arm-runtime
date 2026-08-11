"""Strict v3/v4 acceptance eval (isometric torque targets). On the delta-above-rest
vector (rest is zeros, so delta == the level vector) at the movement's TOP level, per
movement:
  1. the anatomically-expected agonist is the #1 channel,
  2. NO antagonist in the top-3,
  3. flex vs ext of the same digit/axis are separable (cosine < 0.3),
  4. graded: agonist increases monotonically along the movement's OWN level schedule;
     level 0 is all-zero,
  5. report saturation.
Schema v4 gives the weak digit extensors a dense, low-amplitude sinusoidal-sweep
schedule via `movement_schedules[m].levels` (more levels than the default `levels`);
every check generalises to each movement's own schedule length. Prints a pass table."""
import json
import numpy as np

P = 'tools/inverse_targets_export/biomech_inverse_targets.json'
data = json.load(open(P))
ch = data["channels"]; ci = {n: i for i, n in enumerate(ch)}
default_levels = data["levels"]
schedules = data.get("movement_schedules", {})   # v4: per-movement level/kind overrides


def levels_for(mv):
    """This movement's effective ascending level schedule (v4 override or default)."""
    return schedules.get(mv, {}).get("levels", default_levels)


def kind_for(mv):
    return schedules.get(mv, {}).get("target_kind", data.get("target_kind", "torque_isometric"))

AGON = {
    "thumb_flex": ["FPL", "OP"], "thumb_ext": ["EPL", "EPB", "APL"],
    "index_flex": ["FDS2", "FDP2"], "index_ext": ["EDC2", "EIP"],
    "middle_flex": ["FDS3", "FDP3"], "middle_ext": ["EDC3"],
    "ring_flex": ["FDS4", "FDP4"], "ring_ext": ["EDC4"],
    "little_flex": ["FDS5", "FDP5"], "little_ext": ["EDC5", "EDM"],
    "wrist_flex": ["FCR", "FCU", "PL"], "wrist_ext": ["ECRL", "ECRB", "ECU"],
    "wrist_radial": ["FCR", "ECRL", "ECRB"], "wrist_ulnar": ["FCU", "ECU"],
}
# antagonist = the opposing movement's agonists
ANTI = {
    "thumb_flex": "thumb_ext", "thumb_ext": "thumb_flex",
    "index_flex": "index_ext", "index_ext": "index_flex",
    "middle_flex": "middle_ext", "middle_ext": "middle_flex",
    "ring_flex": "ring_ext", "ring_ext": "ring_flex",
    "little_flex": "little_ext", "little_ext": "little_flex",
    "wrist_flex": "wrist_ext", "wrist_ext": "wrist_flex",
    "wrist_radial": "wrist_ulnar", "wrist_ulnar": "wrist_radial",
}
PAIRS = [("thumb_flex", "thumb_ext"), ("index_flex", "index_ext"),
         ("middle_flex", "middle_ext"), ("ring_flex", "ring_ext"),
         ("little_flex", "little_ext"), ("wrist_flex", "wrist_ext"),
         ("wrist_radial", "wrist_ulnar")]


def cos(a, b):
    a = np.asarray(a); b = np.asarray(b)
    na, nb = np.linalg.norm(a), np.linalg.norm(b)
    return float(a @ b / (na * nb)) if na > 1e-9 and nb > 1e-9 else 0.0


rows = []
allpass = True
for mv in sorted(data["movements"]):
    g = np.array(data["movements"][mv])       # [level][channel]
    levels_m = levels_for(mv)
    # shape contract: one row per level in this movement's own schedule
    shape_ok = len(g) == len(levels_m)
    full = g[-1]                              # top of THIS movement's schedule
    order = [i for i in np.argsort(-full) if full[i] > 1e-6]
    top1 = ch[order[0]] if order else "-"
    top3 = [ch[i] for i in order[:3]]
    agon = AGON[mv]
    anti = AGON[ANTI[mv]]
    c1 = top1 in agon                                     # agonist is #1
    c2 = not any(a in top3 for a in anti)                 # no antagonist in top-3
    # grading: each agonist channel monotonic non-decreasing along the schedule; L0 zero
    l0zero = float(np.max(np.abs(g[0]))) < 1e-6
    mono = all(all(g[k][ci[a]] + 1e-6 >= g[k - 1][ci[a]] for k in range(1, len(g)))
               for a in agon if a in ci)
    c3 = l0zero and mono and shape_ok
    ok = c1 and c2 and c3
    allpass &= ok
    kind = "sin" if kind_for(mv).endswith("sinusoid") else "hold"
    rows.append((mv, top1, "OK" if c1 else "no", "OK" if c2 else "no",
                 "OK" if c3 else "no", f"{kind}x{len(g)}", top3))

print(f"{'movement':13} {'#1':7} {'agon#1':6} {'noAnti':6} {'graded':6} {'sched':7} top3")
for mv, t1, a, b, c, sched, top3 in rows:
    print(f"{mv:13} {t1:7} {a:>6} {b:>6} {c:>6} {sched:7} {', '.join(top3)}")

print("\nflex/ext separability (cosine at full level; want < 0.3):")
sep_ok = True
for x, y in PAIRS:
    c = cos(data["movements"][x][-1], data["movements"][y][-1])
    sep_ok &= c < 0.3
    print(f"  {x:13} vs {y:13} cos={c:+.3f} {'OK' if c < 0.3 else 'FAIL'}")

# low-amplitude band: the sinusoid extension movements must stay under the TARGET_PEAK
# (~0.9) ceiling -- they sweep the weak low band, not full effort.
TARGET_PEAK = 0.9
band_ok = True
sin_mvs = [mv for mv in sorted(data["movements"]) if kind_for(mv).endswith("sinusoid")]
if sin_mvs:
    print("\nsinusoid extension low-band (peak activation must be < %.2f):" % TARGET_PEAK)
    for mv in sin_mvs:
        peak = float(np.max(data["movements"][mv]))
        ok = peak < TARGET_PEAK
        band_ok &= ok
        print(f"  {mv:13} peak={peak:.3f} {'OK' if ok else 'FAIL'}")

# saturation
n = sum(len(g) for g in data["movements"].values())
sat = sum(1 for g in data["movements"].values() for v in g if max(v) >= 0.999999)
print(f"\nsaturated cells: {sat}/{n} ({100*sat/n:.1f}%; want <5%)")
print(f"\nOVERALL: {'PASS' if (allpass and sep_ok and band_ok and sat/n < 0.05) else 'PARTIAL — see rows'}")
