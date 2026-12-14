#!/usr/bin/env python3
"""Analyse an fpv --trace run: join air and ground CSVs on the air slot number.

usage: tools/trace_analyze.py traces/run9            (reads run9_air.csv + run9_ground.csv)
       tools/trace_analyze.py AIR.csv GROUND.csv
       tools/trace_analyze.py traces/run7 traces/run9 ...   (one summary line per run)

Stdlib only. Delivery = ground payload frames / air sent frames over slots both
sides saw while the ground was locked.
"""
import csv
import os
import statistics as st
import sys
from collections import defaultdict


def load(air_path, ground_path):
    air = {int(r["slot"]): r for r in csv.DictReader(open(air_path))}
    ground = list(csv.DictReader(open(ground_path)))
    return air, ground


def i(r, k):
    return int(r[k])


def analyse(name, air, ground, verbose=True):
    lock = {i(r, "slot"): r for r in ground if r["state"] == "lock"}
    common = sorted(set(air) & set(lock))
    if not common:
        print(f"{name}: no slot seen by both sides (channel lists or seeds differ?)")
        return None
    mism = [s for s in common if air[s]["channel"] != lock[s]["channel"]]
    sent = sum(i(air[s], "sent") for s in common)
    recv = sum(i(lock[s], "payload") for s in common)
    dur = i(air[max(air)], "t_us") / 1e6
    deliv = 100.0 * recv / sent if sent else 0.0
    dead = [s for s in common if i(lock[s], "frames") == 0 and i(air[s], "sent") > 0]
    scans = sum(1 for r in ground if r["state"] == "scan")
    crc = sum(i(lock[s], "crc_drop") for s in common)
    rate = sum(i(r, "bytes") for r in air.values()) * 8 / dur / 1000 if dur else 0

    if not verbose:
        print(f"{name:>8}: {deliv:5.1f}% delivered  {dur:6.1f}s  {rate:5.0f} kbit/s  "
              f"scans={scans} dead={len(dead)} crc={crc} mismatch={len(mism)}")
        return deliv

    print(f"== {name}")
    print(f"duration {dur:.1f} s, {len(air)} air slots, air rate {rate:.0f} kbit/s")
    print(f"delivered {recv}/{sent} = {deliv:.1f}%   crc_drop {crc}   "
          f"empty slots {len(dead)}   ground scan rows {scans}")
    if mism:
        print(f"!! channel mismatch in {len(mism)} slots: the two sides hop different "
              f"lists or seeds (first slots: {mism[:8]})")
    sw = [i(r, "switch_us") for s, r in air.items() if s > 1]
    rt = [i(r, "retune_us") for r in list(lock.values())[1:]]
    if sw:
        print(f"air switch_us   median {st.median(sw):.0f}  p90 {sorted(sw)[int(.9 * len(sw))]}  "
              f"max {max(sw)}  >1.5ms {sum(x > 1500 for x in sw)}/{len(sw)}")
    if rt:
        print(f"ground retune_us median {st.median(rt):.0f}  max {max(rt)}")
    drops = sum(i(r, "drop") for r in air.values())
    print(f"air queue drops {drops}, max queue {max(i(r, 'queue') for r in air.values())}")

    print("\nper channel:   slots   sent   recv  deliv%   crc  empty  rssi   snr")
    per = defaultdict(lambda: [0, 0, 0, 0, 0, [], []])
    for s in common:
        a, g = air[s], lock[s]
        p = per[int(a["channel"])]
        p[0] += 1
        p[1] += i(a, "sent")
        p[2] += i(g, "payload")
        p[3] += i(g, "crc_drop")
        p[4] += s in dead
        if i(g, "frames"):
            p[5].append(float(g["rssi"]))
            p[6].append(float(g["snr"]))
    for ch in sorted(per):
        sl, se, re_, cr, de, rs, sn = per[ch]
        print(f"  {ch:>4}        {sl:6} {se:6} {re_:6}  {100 * re_ / se if se else 0:6.1f} "
              f"{cr:5} {de:6} {st.mean(rs) if rs else 0:5.1f} {st.mean(sn) if sn else 0:5.1f}")

    def bucket(us):
        return "<0.5ms" if us < 500 else "<1.5ms" if us < 1500 else "<3ms" if us < 3000 else ">=3ms"
    b = defaultdict(lambda: [0, 0])
    for s in common:
        k = bucket(i(air[s], "switch_us"))
        b[k][0] += i(air[s], "sent")
        b[k][1] += i(lock[s], "payload")
    print("\ndelivery vs air switch time (flat = sync is fine; rising = ground retunes late):")
    for k in ["<0.5ms", "<1.5ms", "<3ms", ">=3ms"]:
        if b[k][0]:
            print(f"  {k:>7}: {100 * b[k][1] / b[k][0]:5.1f}%  ({b[k][0]} sent)")

    t = defaultdict(lambda: [0, 0])
    slot_s = (i(air[min(air) + 1], "t_us") - i(air[min(air)], "t_us")) / 1e6 if len(air) > 1 else 0.02
    for s in common:
        k = int(s * slot_s // 10)
        t[k][0] += i(air[s], "sent")
        t[k][1] += i(lock[s], "payload")
    print("\ndelivery per 10 s:", " ".join(f"{100 * v[1] / v[0]:.0f}" if v[0] else "-"
                                         for _, v in sorted(t.items())))
    return deliv


def paths(arg):
    base = arg[:-8] if arg.endswith("_air.csv") else arg
    return base + "_air.csv", base + "_ground.csv", os.path.basename(base)


def main(argv):
    if len(argv) == 2 and argv[0].endswith(".csv") and argv[1].endswith(".csv"):
        analyse(os.path.basename(argv[0]), *load(argv[0], argv[1]))
        return 0
    if not argv:
        print(__doc__)
        return 2
    many = len(argv) > 1
    for a in argv:
        ap, gp, name = paths(a)
        if not (os.path.exists(ap) and os.path.exists(gp)):
            print(f"{name}: missing {ap} or {gp}")
            continue
        analyse(name, *load(ap, gp), verbose=not many)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
