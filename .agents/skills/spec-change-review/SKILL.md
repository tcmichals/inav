---
name: spec-change-review
runs_on: host
verifies: "Every changed line is governed by a requirement, and changed requirements are checked again."
description: "Check skill. Run when a requirement names it in its Verified by line, and before every commit."
---
# Review a change against the specification

```bash
# SpecTrace comes from the AbstractX checkout: $ABSTRACTX_PATH
python3 $ABSTRACTX_PATH/tools/spectrace_matrix.py --root . --check-drift
python3 $ABSTRACTX_PATH/tools/spectrace_matrix.py --root . --check-skills
python3 tools/upstream.py check          # where INAV's and Betaflight's code went
ctest --test-dir build -j3 --output-on-failure
```

**Passes when** all four are clean, every changed part of the code has a requirement that still says what the code does, and each number in a changed
document was measured with this code.

**Evidence**: the output, in the commit message.
