#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Sirac Ozmen
#
# The fuzz targets' seeds against the suites that write them: runs each
# line of tools/seeds.txt with the build's suite, writing into a
# temporary directory, and compares what it wrote with test/seeds. Fails
# on a seed whose bytes differ, a seed no line writes and a file a line
# writes that is not committed, so a seed a format change left behind
# fails its pull request instead of feeding the fuzzers files that no
# longer open. A container's writer version (bytes 16 to 21 of a file
# that starts with "MANI") is left out of the comparison: a release
# changes it in every checkpoint, and the seeds of assets written by 0.17
# and before still hold theirs. Only a checkpoint's restore reads it, and
# fuzz_checkpoint writes the current version into the inputs it mends.
#
# usage: check_seeds.py BUILD            (compare)
#        check_seeds.py BUILD --write    (write the seeds that differ)
#        check_seeds.py --targets        (the suites' targets, one a line)

import os
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SEEDS = os.path.join(ROOT, "test", "seeds")
LIST = os.path.join(ROOT, "tools", "seeds.txt")
VERSION = slice(16, 22)


def lines():
    """The list's lines as (number, suite, option, seeds)."""
    out = []
    with open(LIST, encoding="utf-8") as f:
        for number, line in enumerate(f, 1):
            words = line.split()
            if not words or words[0].startswith("#"):
                continue
            if len(words) < 3 or not words[1].startswith("--"):
                sys.exit(f"tools/seeds.txt:{number}: expected a suite, an option and seeds")
            out.append((number, words[0], words[1], words[2:]))
    return out


def files(top):
    """Every file under top but dot files (test/seeds/.gitattributes), as
    paths relative to it with '/'."""
    found = set()
    for directory, _, names in os.walk(top):
        for name in names:
            if name.startswith("."):
                continue
            rel = os.path.relpath(os.path.join(directory, name), top)
            found.add(rel.replace(os.sep, "/"))
    return found


def same(a, b):
    """Whether two seeds' bytes match, a container's writer version aside."""
    if len(a) != len(b):
        return False
    if a[:4] == b"MANI" and b[:4] == b"MANI" and len(a) >= 48:
        return a[:VERSION.start] == b[:VERSION.start] and a[VERSION.stop:] == b[VERSION.stop:]
    return a == b


def suite(build, name):
    for path in (os.path.join(build, "test_" + name), os.path.join(build, "test_" + name + ".exe")):
        if os.path.isfile(path):
            return path
    sys.exit(f"check_seeds: no test_{name} in {build}; build the suites first")


def main():
    args = sys.argv[1:]
    if args == ["--targets"]:
        print("\n".join(sorted({"test_" + s for _, s, _, _ in lines()})))
        return 0
    if len(args) not in (1, 2) or (len(args) == 2 and args[1] != "--write"):
        sys.exit("usage: check_seeds.py BUILD [--write] | --targets")
    build, write = os.path.abspath(args[0]), len(args) == 2
    failures = []
    with tempfile.TemporaryDirectory() as temp:
        for number, name, option, seeds in lines():
            paths = [os.path.join(temp, s) for s in seeds]
            for p in paths:
                os.makedirs(os.path.dirname(p), exist_ok=True)
            run = subprocess.run([suite(build, name), option, *paths], cwd=ROOT,
                                 stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, check=False)
            if run.returncode != 0:
                failures.append(f"tools/seeds.txt:{number}: test_{name} {option} failed "
                                f"({run.returncode}): {run.stderr.decode(errors='replace').strip()}")
        written, committed = files(temp), files(SEEDS)
        for rel in sorted(committed - written):
            failures.append(f"test/seeds/{rel}: no line of tools/seeds.txt writes it")
        for rel in sorted(written):
            with open(os.path.join(temp, rel), "rb") as f:
                new = f.read()
            target = os.path.join(SEEDS, rel)
            old = None
            if rel in committed:
                with open(target, "rb") as f:
                    old = f.read()
            if old is not None and same(old, new):
                continue
            if write:
                os.makedirs(os.path.dirname(target), exist_ok=True)
                shutil.copyfile(os.path.join(temp, rel), target)
                print(f"wrote test/seeds/{rel}")
            elif old is None:
                failures.append(f"test/seeds/{rel}: written by its suite but not committed")
            else:
                failures.append(f"test/seeds/{rel}: differs from what its suite writes")
    for failure in failures:
        print(failure, file=sys.stderr)
    if failures and not write:
        print("check_seeds: write them again with tools/check_seeds.py BUILD --write", file=sys.stderr)
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
