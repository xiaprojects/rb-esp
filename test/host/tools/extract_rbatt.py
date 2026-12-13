#!/usr/bin/env python3
"""Cut a window of $RBATT sentences out of an RB-01 serial dump into a fixture.

The RB-01 DumpFile (serialout_nmeaN.txt) holds what the RB-02 sent on its USB
console: $RBATT and $RBAIR at 10 Hz, interleaved with console text such as
"Traffic update ...". Rows are counted over the $RBATT sentences with at least
17 numeric fields, the same count the fixture header records, so a window can be
found again in the dump.

usage: extract_rbatt.py --dump serialout_nmea1.txt --from 97380 --to 98340 \
           --title "..." --out fixtures/attitude_xxx.nmea
"""
import argparse
import sys


def rbatt_rows(path):
    with open(path, errors="replace") as f:
        for line in f:
            i = line.find("$RBATT,")
            if i < 0:
                continue
            sentence = line[i:].strip()
            fields = sentence[7:].split("*")[0].split(",")
            try:
                [float(x) for x in fields[:17]]
            except ValueError:
                continue
            if len(fields) < 17:
                continue
            yield sentence


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dump", required=True)
    ap.add_argument("--from", dest="first", type=int, required=True)
    ap.add_argument("--to", dest="last", type=int, required=True)
    ap.add_argument("--title", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    out = [
        f"# {a.title}",
        f"# $RBATT rows {a.first}..{a.last} of the dump, 10 Hz, as the RB-02 sent them.",
        "# Fields: roll, pitch, yaw (deg, heading-roll-pitch order until 1.7.3),",
        "# accel x(up) y(right) z(nose) g, gyro x(yaw) y(pitch) z(roll) deg/s,",
        "# GPS along-track, GPS right-of-track g, 4 x 0, compass, alpha (1 - beta), turn rate.",
        f"# Regenerate: tools/extract_rbatt.py --from {a.first} --to {a.last}",
    ]
    for row, sentence in enumerate(rbatt_rows(a.dump)):
        if row > a.last:
            break
        if row >= a.first:
            out.append(sentence)
    if len(out) - 6 != a.last - a.first + 1:
        sys.exit("window runs past the end of the dump")
    with open(a.out, "w") as f:
        f.write("\n".join(out) + "\n")


if __name__ == "__main__":
    main()
