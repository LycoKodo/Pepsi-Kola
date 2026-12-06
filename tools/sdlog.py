#!/usr/bin/env python3
"""Takes the SD card's run files back out of a terminal capture.

On the robot, the SD dump (see include/runlog.hpp, runlog::dumpLatest) prints a run file between
  [SDLOG] BEGIN file=run_003.log bytes=N
  |<each line of the file>
  [SDLOG] END file=run_003.log lines=N bytes=N sum=S
This reads a `pros terminal --output` capture, writes each file found to --out (default docs/logs/sd) and checks
it against its END line. A file whose lines were lost on the way is written as NAME.damaged and reported.

    python3 tools/sdlog.py docs/logs/field_1206.log
"""
import argparse, os, re, sys

BEGIN = re.compile(r"\[SDLOG\] BEGIN file=(\S+) bytes=(\d+)")
END = re.compile(r"\[SDLOG\] END file=(\S+) lines=(\d+) bytes=(\d+) sum=(\d+)")


def extract(text):
    """-> list of (name, [lines without the bar], end line's (lines, bytes, sum) or None)"""
    found, name, rows = [], None, []
    for raw in text.split("\n"):
        line = raw.rstrip("\r")
        m = BEGIN.search(line)
        if m:
            if name is not None: found.append((name, rows, None))  # a BEGIN with no END before it
            name, rows = m.group(1), []
            continue
        m = END.search(line)
        if m and name is not None:
            found.append((name, rows, (int(m.group(2)), int(m.group(3)), int(m.group(4)))))
            name, rows = None, []
            continue
        if name is not None and line.startswith("|"):
            rows.append(line[1:])
    if name is not None: found.append((name, rows, None))
    return found


def check(rows, end):
    """-> None if the rows are the file the END line describes, else what is wrong"""
    if end is None: return "no END line arrived"
    data = "".join(r + "\n" for r in rows).encode("utf-8", "surrogateescape")
    lines, size, total = end
    if len(rows) != lines: return f"{len(rows)} of {lines} lines arrived"
    if len(data) != size: return f"{len(data)} of {size} bytes arrived"
    if sum(data) & 0xFFFFFFFF != total: return "checksum mismatch: a line was changed on the way"
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("capture")
    ap.add_argument("--out", default="docs/logs/sd")
    a = ap.parse_args()
    text = open(a.capture, "rb").read().decode("utf-8", "surrogateescape")
    found = extract(text)
    if not found:
        print("sdlog: no [SDLOG] BEGIN in", a.capture)
        return 1
    os.makedirs(a.out, exist_ok=True)
    best = {}  # one result per file name: an intact copy beats a damaged one, later beats earlier
    for name, rows, end in found:
        wrong = check(rows, end)
        if name not in best or wrong is None or best[name][1] is not None: best[name] = (rows, wrong)
    bad = 0
    for name, (rows, wrong) in sorted(best.items()):
        path = os.path.join(a.out, os.path.basename(name) + (".damaged" if wrong else ""))
        with open(path, "wb") as f: f.write("".join(r + "\n" for r in rows).encode("utf-8", "surrogateescape"))
        print(f"{path}: {len(rows)} lines, " + (f"DAMAGED ({wrong}): dump it again, over the cable to the brain" if wrong else "intact"))
        bad += wrong is not None
    return 2 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
