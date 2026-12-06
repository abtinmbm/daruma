"""Export the chassis plates to DXF in cad/out/ (red = cut, blue = engrave).

Run from the repo root: uv run --project sim python cad/plate.py
The geometry lives in sim/src/daruma/chassis.py so its tests run in CI.
"""

from pathlib import Path

from daruma import chassis


def main() -> None:
    out = Path(__file__).resolve().parent / "out"
    for path in chassis.export(out):
        print("wrote", path)
    for need, chosen in chassis.screw_lengths().values():
        assert need <= chosen
    todo = chassis.pending()
    if todo:
        print("NOT READY TO CUT, pending:")
        for item in todo.values():
            print(" -", item)


if __name__ == "__main__":
    main()
