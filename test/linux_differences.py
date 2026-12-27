#!/usr/bin/env python3
# @verifies [SPEC-IR-27] docs/SPECIFICATION.md
"""linux_differences.py <source folder>: every place where INAV asks SITL_BUILD is in docs/LINUX_DIFFERENCES.md"""
import pathlib, re, sys
root = pathlib.Path(sys.argv[1])
main = root / "external/inav/src/main"
found = {}
for f in main.rglob("*.[ch]"):
    n = sum(bool(re.match(r"\s*#\s*(if|ifdef|ifndef|elif)\b.*\bSITL_BUILD\b", l)) for l in f.read_text(errors="replace").splitlines())
    if n: found[str(f.relative_to(main))] = n
listed = {m[1]: int(m[2]) for m in re.finditer(r"^\| `([^`]+\.[ch])` \| (\d+) \|", (root / "docs/LINUX_DIFFERENCES.md").read_text(), re.M)}
for f in sorted(found.keys() | listed.keys()):
    if found.get(f, 0) != listed.get(f, 0): print(f"{f}: {found.get(f, 0)} places in INAV, {listed.get(f, 0)} in the list")
print(f"{sum(found.values())} places in {len(found)} files")
sys.exit(found != listed or not found)
