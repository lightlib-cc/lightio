#!/usr/bin/env python3
"""unfix.py — take a fix out of a copy of lightio's sources (V.1).

    python3 tests/sim/unfix.py UNFIX SRC OUT

copies SRC/*.c into OUT and applies UNFIX, a file of
tests/sim/unfix/, to the copy. An unfix is a list of replacements, each

    @@ src/FILE
    <<<
    lines as they are in the source
    ===
    lines that replace them
    >>>

where the old lines must occur in the file exactly once, as the earlier
replacements of the unfix left it; lines that begin with "#" outside a
replacement are comments. A replacement whose old lines are not there, or
are there twice, fails, naming the unfix and the file: the source has
moved on since the unfix was written, which is then written again for it.
Only .c files are copied, and only they may be changed: the copies are
compiled with -Isrc, so that their headers are src/'s, and the simulated
kernel, built against src/ring.h, and the unfixed loop agree on every
struct.
"""

import os
import shutil
import sys


def fail(message):
    sys.stderr.write("unfix: %s\n" % message)
    sys.exit(1)


def parse(path):
    edits = []
    target = None
    state = "out"
    old, new = [], []
    with open(path) as f:
        for number, line in enumerate(f, 1):
            where = "%s:%d" % (path, number)
            text = line.rstrip("\n")
            if state == "out":
                if text.startswith("#") or not text.strip():
                    continue
                if text.startswith("@@ "):
                    target = text[3:].strip()
                    if not target.startswith("src/") or not target.endswith(".c"):
                        fail("%s: only src/*.c may be changed, not %s" % (where, target))
                    state = "file"
                    continue
                fail("%s: expected '@@ src/FILE' or a comment" % where)
            elif state == "file":
                if text != "<<<":
                    fail("%s: expected '<<<'" % where)
                state, old, new = "old", [], []
            elif state == "old":
                if text == "===":
                    state = "new"
                else:
                    old.append(line)
            elif state == "new":
                if text == ">>>":
                    if not old:
                        fail("%s: a replacement with no old lines" % where)
                    edits.append((target, "".join(old), "".join(new)))
                    state = "out"
                else:
                    new.append(line)
    if state != "out":
        fail("%s: ends inside a replacement" % path)
    if not edits:
        fail("%s: no replacement" % path)
    return edits


def main():
    if len(sys.argv) != 4:
        fail("usage: unfix.py UNFIX SRC OUT")
    unfix, src, out = sys.argv[1:]
    edits = parse(unfix)
    os.makedirs(out, exist_ok=True)
    for name in sorted(os.listdir(src)):
        if name.endswith(".c"):
            shutil.copyfile(os.path.join(src, name), os.path.join(out, name))
    for target, old, new in edits:
        path = os.path.join(out, os.path.basename(target))
        if not os.path.exists(path):
            fail("%s: there is no %s" % (unfix, target))
        with open(path) as f:
            text = f.read()
        count = text.count(old)
        if count != 1:
            fail("%s: its lines for %s are there %d times, not once: write it again for the source as it is"
                 % (unfix, target, count))
        with open(path, "w") as f:
            f.write(text.replace(old, new))


if __name__ == "__main__":
    main()
