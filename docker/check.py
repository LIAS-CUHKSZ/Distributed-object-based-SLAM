#!/usr/bin/env python3
"""Compare the results of demo.sh with the paper; print PASS or FAIL.

The limits were fixed before the first run:
  P1  curve of main1 as released against the authors' PDF: mean difference < 0.02 m
  P2  Table I, simulation 1: DInCIKFc within 25 % of 0.173 m; order of the methods
  P3  Table I, simulation 2: DInCIKFc within 50 % of 0.082 m; better than SCI and InEKF
  P4  Table II: DInCIKFc within 20 % of 0.013, 0.012 and 0.014 m
"""
import re
import sys
from pathlib import Path


def averages(folder, tag):
    """Return the average position error of each method that ran."""
    text = (folder / f"{tag}.log").read_text(encoding="utf-8")
    found = re.findall(rf"^\[eval\] {tag} method(\d) pos .* avg ([\d.]+)$", text, re.M)
    return {int(method): float(value) for method, value in found}


def main():
    folder, mode = Path(sys.argv[1]), sys.argv[2]
    checks = []
    text = (folder / "reference.log").read_text(encoding="utf-8")
    difference = float(re.search(r"mean abs difference ([\d.]+)", text).group(1))
    checks.append(("P1 authors' curve", difference < 0.02, f"mean difference {difference:.5f} m"))
    sim1 = averages(folder, "sim1")
    near = abs(sim1[1] - 0.173) <= 0.25 * 0.173
    detail = f"DInCIKFc {sim1[1]:.3f} m (paper 0.173)"
    if mode == "full":
        near = near and sim1[1] < sim1[2] < sim1[3] < sim1[4]
        detail = f"methods 1-4: {sim1} (paper 0.173, 0.198, 0.240, 1.038)"
    checks.append(("P2 Table I, simulation 1", near, detail))
    if mode == "full":
        sim2 = averages(folder, "sim2")
        good = abs(sim2[1] - 0.082) <= 0.5 * 0.082 and sim2[1] < min(sim2[3], sim2[4])
        checks.append(("P3 Table I, simulation 2", good, f"methods 1-4: {sim2} (paper 0.082, 0.093, 0.115, 0.331)"))
    for tag, paper in (("ycb7", 0.013), ("ycb22", 0.012), ("ycb27f", 0.014)):
        value = averages(folder, tag)[1]
        checks.append((f"P4 Table II, {tag}", abs(value - paper) <= 0.2 * paper, f"{value:.4f} m (paper {paper})"))
    for name, good, detail in checks:
        print(f"[demo] {'pass' if good else 'fail'}  {name}: {detail}")
    print(f"[demo] RESULT: {'PASS' if all(good for _, good, _ in checks) else 'FAIL'}")


if __name__ == "__main__":
    main()
