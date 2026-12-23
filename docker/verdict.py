#!/usr/bin/env python3
"""Mean and spread of the runs, next to the paper, and the PASS/FAIL line.

The criterion was fixed before the first run: for each full sequence the mean ATE of the released config is at
most 1.5 times the paper's value, every run covers at least 95 % of the ground truth, and on Anomaly
the ATE with wheel anomaly detection is less than half of the ATE without it (paper: 0.07 against 0.62 m).
"""
import re
import sys
from collections import defaultdict

import numpy as np

PAPER = {"office3": 0.14, "motionblur3": 0.26, "anomaly": 0.07}  # Table III, III, IV, column Ours (m)


def main():
    runs = defaultdict(list)
    with open(sys.argv[1], encoding="utf-8") as handle:
        for line in handle:
            found = re.match(r"\[eval\] (\S+) (\S+) run\d+ (\S+) .*?ate=(\S+).*?coverage=(\S+)", line)
            if found:
                seq, name, window = found.group(1, 2, 3)
                window = "first10s" if window == "first10s" else "full"
                runs[seq, name, window].append((float(found.group(4)), float(found.group(5))))
    ok = True
    for (seq, name, window), values in runs.items():
        ate, cover = np.array(values).T
        text = "[demo] %-13s %-12s %-9s runs=%d ate mean=%.3f min=%.3f max=%.3f coverage min=%.3f" % (
            seq, name, window, len(ate), ate.mean(), ate.min(), ate.max(), cover.min())
        if seq in PAPER and name == "released" and window == "full":
            good = bool(ate.mean() <= 1.5 * PAPER[seq] and cover.min() >= 0.95)
            ok = ok and good
            text += " paper=%.2f %s" % (PAPER[seq], "ok" if good else "NOT within 1.5x or coverage < 0.95")
        print(text)
    with_detection = runs.get(("anomaly", "released", "full"))
    without = runs.get(("anomaly", "no_detect", "full"))
    if with_detection and without:
        ratio = np.mean([v[0] for v in with_detection]) / np.mean([v[0] for v in without])
        good = bool(ratio < 0.5)
        ok = ok and good
        print("[demo] anomaly: ATE with / without detection = %.2f (paper 0.11) %s" % (ratio, "ok" if good else "NOT < 0.5"))
    checked = [seq for seq in PAPER if (seq, "released", "full") in runs]
    if not checked:
        print("[demo] RESULT: NONE (the criterion applies to the released config of %s)" % ", ".join(PAPER))
        return
    if len(checked) < len(PAPER):
        print("[demo] only %s checked" % ", ".join(checked))
    print("[demo] RESULT: %s" % ("PASS" if ok else "FAIL"))


if __name__ == "__main__":
    main()
