#!/usr/bin/env python3
"""Read the plotted curves from a vector PDF exported by MATLAB.

Prints one line per long polyline: number of points and range; with an output
file, writes the points as x,y in axis units.

Usage: pdf_curve.py <file.pdf> <x max> <y max of plot 1> [<y max of plot 2> ...] [-o prefix]
"""
import argparse
import re
import zlib
from pathlib import Path

NUMBER = r"-?\d+(?:\.\d+)?"


def page_stream(data):
    """Return the longest decompressed stream that contains line segments."""
    best = ""
    for match in re.finditer(rb"stream\r?\n(.*?)endstream", data, re.S):
        try:
            text = zlib.decompress(match.group(1)).decode("latin1")
        except zlib.error:
            continue
        if " l\n" in text and len(text) > len(best):
            best = text
    return best


def polylines(text):
    """Return the drawn polylines; a line continues where the last one ended."""
    lines, current = [], []
    for x, y, op in re.findall(rf"^({NUMBER}) ({NUMBER}) ([ml])$", text, re.M):
        point = (float(x), float(y))
        if op == "m" and (not current or current[-1] != point):
            if current:
                lines.append(current)
            current = [point]
        elif op == "l":
            current.append(point)
    if current:
        lines.append(current)
    return lines


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("pdf")
    parser.add_argument("xmax", type=float)
    parser.add_argument("ymax", type=float, nargs="+")
    parser.add_argument("-o", "--output", default="")
    args = parser.parse_args()
    lines = polylines(page_stream(Path(args.pdf).read_bytes()))
    curves = [line for line in lines if len(line) > 100]
    # Axis boxes: horizontal lines, the longest ones; bottom and top per plot.
    spans = [line for line in lines if len(line) == 2 and line[0][1] == line[1][1]]
    width = max(abs(line[0][0] - line[1][0]) for line in spans)
    levels = sorted({line[0][1] for line in spans if abs(line[0][0] - line[1][0]) == width})
    left = min(line[0][0] for line in spans if abs(line[0][0] - line[1][0]) == width)
    print(f"[pdf_curve] axis lines y={levels} left={left} width={width}")
    for number, curve in enumerate(curves):
        plot = min(range(len(args.ymax)), key=lambda k: abs(sum(levels[2 * k:2 * k + 2]) / 2 - curve[len(curve) // 2][1]))
        top, bottom = levels[2 * plot], levels[2 * plot + 1]
        points = [((x - left) / width * args.xmax, (bottom - y) / (bottom - top) * args.ymax[plot]) for x, y in curve]
        print(f"[pdf_curve] curve {number} plot {plot + 1} points {len(points)} "
              f"x {points[0][0]:.1f}..{points[-1][0]:.1f} max {max(p[1] for p in points):.3f}")
        if args.output:
            rows = "\n".join(f"{x:.4f},{y:.6f}" for x, y in points)
            Path(f"{args.output}_{number}.csv").write_text(rows + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
