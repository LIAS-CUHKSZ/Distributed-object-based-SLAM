#!/usr/bin/env python3
"""Compare the errors of a run with a curve read from the authors' PDF.

The figure of the authors shows the norm of the errors of all the robots at
each step (ATE_ALL.m), without the division by the number of robots.

Usage: compare_curve.py <run.csv> <curve.csv> [rot]
"""
import csv
import math
import sys


def load(path):
    with open(path, encoding="utf-8") as handle:
        return [[float(v) for v in row] for row in csv.reader(handle)]


def main():
    run, reference = load(sys.argv[1]), load(sys.argv[2])
    half = len(run[0]) // 2
    columns = slice(half, None) if "rot" in sys.argv[3:] else slice(0, half)
    ours = [math.sqrt(sum(v * v for v in row[columns])) for row in run]
    theirs = [row[1] for row in reference]
    count = min(len(ours), len(theirs))
    differences = [abs(ours[k] - theirs[k]) for k in range(count)]
    print(f"[compare] steps {len(ours)}/{len(theirs)} mean ours {sum(ours) / len(ours):.4f} "
          f"authors {sum(theirs) / len(theirs):.4f} mean abs difference {sum(differences) / count:.5f} "
          f"max {max(differences):.5f}")


if __name__ == "__main__":
    main()
