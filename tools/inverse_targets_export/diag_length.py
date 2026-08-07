"""Foolproof flexion-direction test: perturb one joint's qpos by +delta from
qpos0 and measure the change in each candidate muscle's actuator_length. The
flexor SHORTENS during flexion; so if increasing qpos shortens the flexor,
increasing qpos = flexion (movement toward range[1]); otherwise flexion is toward
range[0]. No moment-sign convention assumed."""
import numpy as np
import mujoco

XML = 'models/packaged/myoHand/model/model.xml'
m = mujoco.MjModel.from_xml_path(XML)
d = mujoco.MjData(m)
anames = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, i) for i in range(m.nu)]
jnames = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j) for j in range(m.njnt)]
aidx = {n: i for i, n in enumerate(anames)}
jqadr = {jnames[j]: m.jnt_qposadr[j] for j in range(m.njnt)}


def length_at(qpos):
    mujoco.mj_resetData(m, d)
    d.qpos[:] = qpos
    mujoco.mj_forward(m, d)
    return d.actuator_length.copy()


L0 = length_at(m.qpos0)
delta = 0.2

cases = [
    ("flexion", ["FCR", "FCU", "PL", "ECRL", "ECRB", "ECU"]),
    ("deviation", ["FCU", "ECU", "FCR", "ECRL"]),
    ("cmc_flexion", ["FPL", "EPL", "EPB", "APL", "OP"]),
    ("mp_flexion", ["FPL", "EPL", "EPB"]),
    ("ip_flexion", ["FPL", "EPL"]),
    ("mcp2_flexion", ["FDP2", "FDS2", "EDC2", "EIP"]),
    ("pm2_flexion", ["FDS2", "FDP2", "EDC2"]),
    ("md2_flexion", ["FDP2", "EDC2"]),
]
print(f"perturb each joint +{delta} rad from qpos0; dL<0 = muscle shortens\n")
for jn, muscles in cases:
    q = m.qpos0.copy()
    q[jqadr[jn]] += delta
    L1 = length_at(q)
    parts = []
    for mus in muscles:
        dL = L1[aidx[mus]] - L0[aidx[mus]]
        parts.append(f"{mus}:{dL:+.4f}")
    print(f"{jn:14} +qpos -> {'  '.join(parts)}")
