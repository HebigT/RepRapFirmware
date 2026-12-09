#!/usr/bin/env python3
"""Summarise flash use by source folder or library from a GNU ld map file.

Usage: flash_usage.py <file.map> [depth]
Counts the input sections placed in flash (.text, .rodata, .ARM.extab/exidx and the load image of .data/.relocate).
"""

import re
import sys
from collections import defaultdict

FLASH_START, FLASH_END = 0x00400000, 0x00500000


def group_name(path, depth):
    path = path.replace("\\", "/")
    m = re.search(r"lib(\w+)\.a\(", path)
    if m:
        return "lib" + m.group(1)
    if "/src/" in path:
        parts = path.split("/src/", 1)[1].split("/")[:-1]
        return "src/" + "/".join(parts[:depth]) if parts else "src"
    return path.rsplit("/", 1)[-1]


def main():
    mapfile = sys.argv[1]
    depth = int(sys.argv[2]) if len(sys.argv) > 2 else 2
    sizes = defaultdict(int)
    pending = None
    in_memory_map = False
    with open(mapfile, errors="replace") as f:
        for line in f:
            if line.startswith("Linker script and memory map"):
                in_memory_map = True
                continue
            if not in_memory_map:
                continue
            # Input sections look like " .text.foo   0x00401234   0x56 path/to/file.o", possibly split over two lines
            m = re.match(r"^ (\.[\w.$]+)\s+0x([0-9a-f]+)\s+0x([0-9a-f]+)\s+(\S.*)$", line)
            if m is None and pending is not None:
                m2 = re.match(r"^\s+0x([0-9a-f]+)\s+0x([0-9a-f]+)\s+(\S.*)$", line)
                if m2:
                    m = (pending, m2.group(1), m2.group(2), m2.group(3))
                pending = None
            elif m is None:
                m3 = re.match(r"^ (\.[\w.$]+)\s*$", line)
                pending = m3.group(1) if m3 else None
                continue
            else:
                m = m.groups()
            if m is None:
                continue
            section, addr, size, path = m[0], int(m[1], 16), int(m[2], 16), m[3]
            if size == 0 or not (FLASH_START <= addr < FLASH_END or section.startswith((".data", ".relocate"))):
                continue
            sizes[group_name(path, depth)] += size
    total = sum(sizes.values())
    for name, size in sorted(sizes.items(), key=lambda kv: -kv[1])[:40]:
        print(f"{size:8d}  {name}")
    print(f"{total:8d}  total")


if __name__ == "__main__":
    main()
