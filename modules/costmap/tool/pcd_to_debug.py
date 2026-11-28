#!/usr/bin/env python3
"""Convert record_to_pcd binary XYZI frames to static-sensor debug input."""

import argparse
import math
import struct
import sys
from decimal import Decimal, InvalidOperation
from pathlib import Path


def load_pcd(path):
    with path.open("rb") as stream:
        header = {}
        for _ in range(32):
            line = stream.readline()
            if not line or len(line) > 1024:
                raise ValueError(f"{path}: invalid PCD header")
            fields = line.decode("ascii").strip().split()
            if not fields or fields[0].startswith("#"):
                continue
            header[fields[0]] = fields[1:]
            if fields[0] == "DATA":
                break
        expected = {
            "FIELDS": ["x", "y", "z", "intensity"],
            "SIZE": ["4", "4", "4", "4"],
            "TYPE": ["F", "F", "F", "F"],
            "COUNT": ["1", "1", "1", "1"],
            "HEIGHT": ["1"],
            "DATA": ["binary"],
        }
        if any(header.get(key) != value for key, value in expected.items()):
            raise ValueError(f"{path}: expected uncompressed binary XYZI PCD")
        count = int(header["POINTS"][0])
        if count < 0 or count > 10_000_000 or header["WIDTH"] != [str(count)]:
            raise ValueError(f"{path}: invalid point count")
        payload = stream.read(count * 16 + 1)
        if len(payload) != count * 16:
            raise ValueError(f"{path}: PCD payload size mismatch")
        points = [
            (x, y, z)
            for x, y, z, _ in struct.iter_unpack("<ffff", payload)
            if math.isfinite(x) and math.isfinite(y) and math.isfinite(z)
        ]
    try:
        ns = Decimal(path.stem.split("_", 1)[0]) * 1_000_000_000
        if not ns.is_finite() or ns < 0 or ns != ns.to_integral_value():
            raise ValueError
        timestamp = int(ns)
    except (InvalidOperation, ValueError):
        raise ValueError(f"{path}: filename must start with seconds") from None
    return timestamp, points, count


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("pcd", nargs="+", type=Path, help="frames in time order")
    args = parser.parse_args()
    previous = -1
    for path in args.pcd:
        timestamp, points, total = load_pcd(path)
        if timestamp <= previous:
            raise ValueError(f"{path}: timestamps must strictly increase")
        print("FRAME", timestamp, 0, 0, 0, len(points))
        for point in points:
            print(*point)
        print(f"{path.name}: {len(points)}/{total} finite points", file=sys.stderr)
        previous = timestamp


if __name__ == "__main__":
    try:
        main()
    except (OSError, UnicodeDecodeError, KeyError, ValueError) as error:
        print(f"pcd_to_debug: {error}", file=sys.stderr)
        sys.exit(1)
