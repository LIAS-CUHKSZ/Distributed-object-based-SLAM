#!/usr/bin/env python3
"""Write a copy of a main script of the authors with the settings of one run.

The live scripts keep their settings in the code (data set, methods, initial
deviation). This script changes only those lines and the Windows path
separator; it stops if a line it expects is missing.

Usage: prepare.py <main .m file> <output .m file> <data set> <methods> [--set NAME ...]
  methods: five digits, for example 10000 for method 1 only
  --bias3 X    initial deviation of robot 3 along x, in metres
  --replace A B    replace the text A (must occur) by B; may be repeated
"""
import argparse
import re
from pathlib import Path


def substitute(pattern, new, text, what):
    text, count = re.subn(pattern, lambda _: new, text, count=1, flags=re.M)
    if count != 1:
        raise SystemExit(f"[prepare] line not found: {what}")
    return text


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source")
    parser.add_argument("target")
    parser.add_argument("dataset")
    parser.add_argument("methods")
    parser.add_argument("--bias3", type=float, default=0.0)
    parser.add_argument("--replace", nargs=2, action="append", default=[])
    args = parser.parse_args()

    text = Path(args.source).read_text(encoding="utf-8")
    flags = ",".join(args.methods)
    text = substitute(r"^datasetname='[^']*';", f"datasetname='{args.dataset}';", text, "datasetname")
    text = substitute(r"\['dataset\\',", "['dataset/',", text, "datapath")
    text = substitute(r"^Method=\[[^\]]*\];", f"Method=[{flags}];", text, "Method")
    if args.bias3:
        head = r"^bia_p_imu =\[0,0,0;\s*0,0,0;\s*0,0,0;\s*0,0,0;\s*0,0,0\];"
        new = f"bia_p_imu =[0,0,0;0,0,0;{args.bias3},0,0;0,0,0;0,0,0];"
        text = substitute(head, new, text, "bia_p_imu")
    for old, new in args.replace:
        if old not in text:
            raise SystemExit(f"[prepare] text not found: {old}")
        text = text.replace(old, new)
    Path(args.target).write_text(text, encoding="utf-8")


if __name__ == "__main__":
    main()
