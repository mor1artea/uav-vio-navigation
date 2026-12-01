#!/usr/bin/env python3
"""Compare nonempty trajectory CSVs exactly, except for runtime timings (ms_*)."""
import argparse
import csv
import re
from decimal import Decimal

TIMESTAMP = "timestamp [ns]"
INTEGER = re.compile(r"[+-]?[0-9]+")
NUMBER = re.compile(r"[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)(?:[eE][+-]?[0-9]+)?")


def read_trajectory(path):
    with open(path, newline="") as source:
        reader = csv.reader(source, strict=True)
        header = next(reader, [])
        if header:
            header[0] = header[0].removeprefix("#").strip()
        if (not header or header[0] != TIMESTAMP or not all(header)
                or len(set(header)) != len(header)):
            raise ValueError(f"{path}: invalid trajectory header")
        rows = []
        for line, row in enumerate(reader, 2):
            if len(row) != len(header) or not INTEGER.fullmatch(row[0]):
                raise ValueError(f"{path}:{line}: invalid row width or integer nanosecond timestamp")
            stamp = int(row[0])
            if rows and stamp <= rows[-1][0]:
                raise ValueError(f"{path}:{line}: timestamps must increase")
            values = [stamp]
            for name, field in zip(header[1:], row[1:]):
                if field.lower() == "nan":
                    values.append(None)
                elif NUMBER.fullmatch(field):
                    values.append(Decimal(field))
                else:
                    raise ValueError(f"{path}:{line}: invalid numeric value for {name}: {field!r}")
            rows.append(values)
    if not rows:
        raise ValueError(f"{path}: zero poses")
    return header, rows


def identical(a, b):
    try:
        ha, rows_a = read_trajectory(a)
        hb, rows_b = read_trajectory(b)
    except (OSError, ValueError, ArithmeticError, csv.Error) as exc:
        return False, str(exc)
    if ha != hb:
        return False, "CSV headers differ (including column order)"
    if len(rows_a) != len(rows_b):
        return False, f"row counts differ: {len(rows_a)} vs {len(rows_b)}"
    keep = [i for i, col in enumerate(ha) if not col.startswith("ms_")]
    for line, (x, y) in enumerate(zip(rows_a, rows_b), 2):
        for i in keep:
            if x[i] != y[i]:
                return False, f"line {line}, {ha[i]}: {x[i]} vs {y[i]}"
    return True, f"{len(rows_a)} rows"


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("reference")
    ap.add_argument("candidate")
    args = ap.parse_args()
    ok, detail = identical(args.reference, args.candidate)
    print(f"{'identical' if ok else 'DIFFERENT'}: {detail}")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
