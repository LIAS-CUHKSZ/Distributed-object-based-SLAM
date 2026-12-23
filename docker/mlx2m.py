#!/usr/bin/env python3
"""Extract the code of MATLAB live scripts (.mlx) into plain .m files.

An .mlx file is a zip archive; matlab/document.xml holds paragraphs, and the
paragraphs with the style "code" hold the source in CDATA text. The code is
written unchanged; paragraphs of prose become comment lines.

Usage: mlx2m.py <source tree> <destination tree>
"""
import sys
import zipfile
from pathlib import Path
from xml.parsers import expat


def read_document(path):
    """Return a list of (style, text) for every paragraph of an .mlx file."""
    with zipfile.ZipFile(path) as archive:
        data = archive.read("matlab/document.xml")
    if b"<!DOCTYPE" in data:
        raise ValueError(f"{path}: unexpected document type declaration")
    paragraphs = []
    state = {"style": "text", "text": [], "in_text": False}

    def start(name, attrs):
        if name == "w:p":
            state["style"], state["text"] = "text", []
        elif name == "w:pStyle":
            state["style"] = attrs.get("w:val", "text")
        elif name == "w:t":
            state["in_text"] = True

    def end(name):
        if name == "w:t":
            state["in_text"] = False
        elif name == "w:p":
            paragraphs.append((state["style"], "".join(state["text"])))

    def chars(text):
        if state["in_text"]:
            state["text"].append(text)

    parser = expat.ParserCreate()
    parser.StartElementHandler = start
    parser.EndElementHandler = end
    parser.CharacterDataHandler = chars
    parser.Parse(data, True)
    return paragraphs


def to_source(paragraphs):
    """Join the code paragraphs; keep the prose as comments."""
    lines = []
    for style, text in paragraphs:
        if style == "code":
            lines.append(text)
        elif text.strip():
            lines.extend("%% " + line for line in text.splitlines())
    return "\n".join(lines) + "\n"


def main():
    source, target = Path(sys.argv[1]), Path(sys.argv[2])
    count = 0
    for path in sorted(source.rglob("*.mlx")):
        out = (target / path.relative_to(source)).with_suffix(".m")
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(to_source(read_document(path)), encoding="utf-8")
        count += 1
    print(f"[mlx2m] {count} live scripts extracted")


if __name__ == "__main__":
    main()
