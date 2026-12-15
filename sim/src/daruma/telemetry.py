"""Turns a saved serial log from the robot into a CSV file.

    python -m daruma.telemetry logs/2026-12-20-first-run.log

writes logs/2026-12-20-first-run.csv: one row per telemetry line, with the run it belongs to (counted from 1 at each
arming; 0 before the first) and the last gains the robot printed, which it does at each arming. Rows between two runs
keep the number of the run before them. The log's other lines, and damaged ones, are left out; the number of damaged
ones is printed.
"""

from __future__ import annotations

import argparse
import codecs
import csv
import re
from pathlib import Path

# firmware/components/control/include/telemetry.h
COLUMNS = ("time_us", "periods", "on", "reason", "tilt_rad", "lean_ref_rad", "accel_angle_rad", "gyro_rad_s", "speed_m_s",
           "volts", "left", "right", "battery_mv", "old_accel", "missed", "work_us", "lost")  # fmt: skip
WHOLE = {"time_us", "periods", "on", "reason", "left", "right", "battery_mv", "old_accel", "missed", "work_us", "lost"}
GAINS = ("angle_kp", "angle_ki", "angle_kd", "speed_kp", "speed_ki")

_COLOURS = re.compile(r"\x1b\[[0-9;]*m")

Row = dict[str, float]


def read_text(path: Path) -> str:
    """PowerShell writes some files as UTF-16, others as UTF-8 with a mark in front."""
    data = path.read_bytes()
    encoding = "utf-16" if data.startswith((codecs.BOM_UTF16_LE, codecs.BOM_UTF16_BE)) else "utf-8-sig"
    return data.decode(encoding, errors="replace")


def _numbers(line: str) -> Row:
    fields = line.split(",")[1:]
    if len(fields) != len(COLUMNS):
        raise ValueError("wrong number of fields")
    return {name: int(x) if name in WHOLE else float(x) for name, x in zip(COLUMNS, fields, strict=True)}


def _gains(line: str) -> Row:
    gains = {name: float(x) for name, x in (f.split("=") for f in line.split(",")[1:])}
    if tuple(gains) != GAINS:
        raise ValueError("not the gains expected")
    return gains


def parse(text: str) -> tuple[list[Row], int]:
    """The rows, and how many lines that should have been one were damaged."""
    rows: list[Row] = []
    gains: Row = dict.fromkeys(GAINS, float("nan"))
    run, was_on, damaged = 0, False, 0
    for raw in text.splitlines():
        line = _COLOURS.sub("", raw).strip()
        if line.startswith("C,") and tuple(line.split(",")[1:]) != COLUMNS:
            raise ValueError("this log comes from firmware with other telemetry columns than this version of the script")
        try:
            if line.startswith("G,"):
                gains = _gains(line)
            elif line.startswith("T,"):
                row = _numbers(line)
                run += bool(row["on"]) and not was_on
                was_on = bool(row["on"])
                rows.append({"run": run, **row, **gains})
        except ValueError:
            damaged += 1
    return rows, damaged


def main() -> None:
    parser = argparse.ArgumentParser(description="Turn a saved serial log into a CSV file.")
    parser.add_argument("log", type=Path)
    parser.add_argument("-o", "--output", type=Path, help="default: next to the log, ending in .csv")
    args = parser.parse_args()
    output = args.output or args.log.with_suffix(".csv")
    if output.resolve() == args.log.resolve():
        parser.error("the output would overwrite the log")
    rows, damaged = parse(read_text(args.log))
    if not rows:
        raise SystemExit(f"no telemetry in {args.log} ({damaged} damaged lines)")
    with output.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, ["run", *COLUMNS, *GAINS])
        writer.writeheader()
        writer.writerows(rows)
    print(f"{output}: {len(rows)} rows, {rows[-1]['run']} runs, {damaged} damaged lines, "
          f"{rows[-1]['lost'] - rows[0]['lost']} records lost on the robot")  # fmt: skip


if __name__ == "__main__":
    main()
