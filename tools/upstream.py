#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# @impl [SPEC-IR-06] docs/SPECIFICATION.md
"""Which INAV or Betaflight function each part of our code came from, and what a new release changes in them.

A tag in our code, on one comment line, paths from src/main:
    @from <inav|betaflight> <file>: <function>, <function> | <state> [SPEC-...]: <why it is taken, or why it differs>
States: same (compared, does the same), different (on purpose), dropped (not needed), unchecked (taken, not compared yet)

  upstream.py check            every tag names a real function; a file we replace has every function tagged
  upstream.py table            the list as Markdown
  upstream.py changes REF      what REF changes in the tagged functions, REF = tag or commit; exit 1 if anything
                               add --project betaflight for Betaflight
Code outside this project: --also DIR, for example the chip drivers.
"""
import argparse, collections, difflib, functools, pathlib, re, subprocess, sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
PIN = {"inav": "940b9281bbefb06b85d442ac5b456c81ae8672c9", "betaflight": "f2dcc029b93038e3bb7db1f6add578cea8463cbb"}
REPLACED = [("inav", "scheduler/scheduler.c"), ("inav", "target/SITL/config.c"), ("inav", "drivers/serial_tcp.c")]   # left out by cmake/inav_hook.cmake
TAG = re.compile(r"@from (\w+) (\S+): ([^|]+)\| *(same|different|dropped|unchecked) \[(SPEC-[A-Z0-9-]+)\]: *(\S.*?)\s*(?:\*/)?$")
KEYWORDS = {"if", "for", "while", "switch", "return", "sizeof", "defined"}


def git(project, *args):
    return subprocess.run(["git", "-C", str(ROOT / "external" / project), *args], capture_output=True, text=True)


@functools.cache
def source(project, ref, path):
    r = git(project, "show", f"{ref}:src/main/{path}")
    return r.stdout if r.returncode == 0 else None


def blank(text):
    """Comments and strings as spaces, same length, so that braces can be counted."""
    return re.sub(r'/\*.*?\*/|//[^\n]*|"(?:\\.|[^"\\\n])*"|\'(?:\\.|[^\'\\\n])+\'',
                  lambda m: re.sub(r"[^\n]", " ", m[0]), text, flags=re.S)


@functools.cache
def functions(text):
    """name -> source text; versions under different #if are joined."""
    found, clean = collections.OrderedDict(), blank(text)
    for m in re.finditer(r"^(?![ \t#}])[^;{}()=]*?\b(\w+)[ \t]*\(", clean, re.M):
        if m[1] in KEYWORDS: continue
        name = m[1]
        if "PROTOTHREAD" in name: name = re.match(r"\s*(\w+)", clean[m.end():])[1]   # INAV: STATIC_PROTOTHREAD(name)
        depth, i = 0, m.end() - 1
        while i < len(clean):
            depth += {"(": 1, ")": -1}.get(clean[i], 0); i += 1
            if depth == 0: break
        rest = re.match(r"\s*\{", clean[i:])
        if not rest: continue
        depth, j = 0, i + rest.end() - 1
        while j < len(clean):
            depth += {"{": 1, "}": -1}.get(clean[j], 0); j += 1
            if depth == 0: break
        found[name] = found.get(name, "") + text[m.start():j].strip() + "\n"
    return found


def tags():
    for d in [ROOT / "src", ROOT / "board", *map(pathlib.Path.resolve, a.also)]:
        for f in sorted(d.rglob("*")):
            if f.suffix not in (".c", ".h", ".cpp", ".hpp"): continue
            for n, line in enumerate(f.read_text().splitlines(), 1):
                if "@from " not in line: continue
                m = TAG.search(line)
                if not m: sys.exit(f"{f}:{n}: cannot read this tag: {line.strip()}")
                for name in (x.strip() for x in m[3].split(",")):
                    yield dict(at=f"{f.relative_to(d.parent)}:{n}", project=m[1], path=m[2], name=name, how=m[4], spec=m[5], why=m[6])


def check():
    bad, seen = [], collections.defaultdict(set)
    for t in tags():
        src = source(t["project"], PIN[t["project"]], t["path"])
        if src is None or t["name"] not in functions(src):
            bad.append(f"{t['at']}: {t['project']} {t['path']} has no function {t['name']}")
        seen[t["project"], t["path"]].add(t["name"])
    for project, path in REPLACED:
        for name in functions(source(project, PIN[project], path)):
            if name not in seen[project, path]: bad.append(f"{path} is replaced, but {name}() has no tag")
    print("\n".join(bad) or f"{sum(map(len, seen.values()))} functions tagged, all found at the pin")
    return bool(bad)


def table():
    print("# Where our code comes from\n\nMade by `tools/upstream.py table`. Do not edit.\n")
    print("| Function | From | State | Requirement | Why | Ours |\n| :--- | :--- | :--- | :--- | :--- | :--- |")
    for t in tags():
        print(f"| `{t['name']}` | {t['project']} `{t['path']}` | {t['how']} | {t['spec']} | {t['why']} | `{t['at'].split(':')[0]}` |")


def changes(project, ref):
    if git(project, "cat-file", "-e", ref + "^{commit}").returncode:
        r = git(project, "fetch", "-q", "--depth", "1", "origin", ref)
        if r.returncode: sys.exit(r.stderr.strip())
        ref = git(project, "rev-parse", "FETCH_HEAD^{commit}").stdout.strip()
    work, by_file = 0, collections.defaultdict(list)
    for t in tags():
        if t["project"] == project: by_file[t["path"]].append(t)
    for path, ts in by_file.items():
        old, new_src = functions(source(project, PIN[project], path)), source(project, ref, path)
        if new_src is None:
            print(f"## {path}: gone in the new version"); work += 1; continue
        new = functions(new_src)
        for t in ts:
            a, b = old[t["name"]], new.get(t["name"])
            if a == b: continue
            work += 1
            print(f"\n## {path}: {t['name']}(), ours {t['at']} ({t['how']}: {t['why']})")
            print("gone in the new version" if b is None else "\n".join(difflib.unified_diff(a.splitlines(), b.splitlines(), "pinned", "new", lineterm="", n=2)))
        rest = lambda text, fs: [l for l in functools.reduce(lambda t, f: t.replace(f, ""), fs.values(), text).splitlines() if l.strip()]
        outside = list(difflib.unified_diff(rest(source(project, PIN[project], path), old), rest(new_src, new), "pinned", "new", lineterm="", n=1))
        if outside: work += 1; print(f"\n## {path}: outside functions (constants, tables, types)\n" + "\n".join(outside))
        for name in new.keys() - old.keys():
            work += 1; print(f"\n## {path}: new function {name}()\n{new[name]}")
    print(f"\n{work} change(s) to carry over by hand" if work else "Nothing to carry over: none of the tagged functions changed")
    return work > 0


p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
p.add_argument("what", choices=["check", "table", "changes"]); p.add_argument("ref", nargs="?")
p.add_argument("--also", action="append", default=[], type=pathlib.Path)
p.add_argument("--project", default="inav", choices=PIN)
a = p.parse_args()
if a.what == "changes" and not a.ref: p.error("changes needs a tag or a commit")
sys.exit({"check": check, "table": table, "changes": lambda: changes(a.project, a.ref)}[a.what]() or 0)
