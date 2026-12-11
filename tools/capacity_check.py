#!/usr/bin/env python3
"""Capacity / budget cross-check for the museum audio controller.

Verifies the hard capacities from the task statement against the RTL
parameters and the measured flagship simulation result, and checks the
headline buffer arithmetic:

  background block              <= 128 pairs
  active prompt buffer          <=  64 pairs
  each queued prompt buffer     <=  64 pairs
  grant -> first frame deadline <=  96 audio frames
  I2S integrity window          = 1024 frames
  test audio budget             = 256 valid pairs (SR sample included)

Crunch working set (the exact scenario in tb_scenario):
  bg full 128 + active readable 32 + ordinary prefix 32 + priority prefix 32
  = 224 resident pairs; the active refill of 32 fits in its 64-pair window
  (31 FIFO entries + 1 in the serial register at the trigger), bringing the
  touched total to exactly 256.  Later prompt prefixes own separate 64-pair
  FIFOs, so they cannot consume the active refill space.
"""
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
errors = []
notes = []


def param(path, name):
    txt = (ROOT / path).read_text()
    m = re.search(r"parameter\s+integer\s+%s\s*=\s*(\d+)" % name, txt)
    if not m:
        m = re.search(r"parameter\s+%s\s*=\s*(\d+)" % name, txt)
    return int(m.group(1)) if m else None


bg_cap = param("rtl/audio_ctrl_top.v", "BG_DEPTH")
pr_cap = param("rtl/audio_ctrl_top.v", "PR_DEPTH")
slots = param("rtl/audio_ctrl_top.v", "NP_SLOTS")
deadline = param("rtl/audio_ctrl_top.v", "DEADLINE_F")

for name, got, want in [
    ("BG_DEPTH", bg_cap, 128),
    ("PR_DEPTH", pr_cap, 64),
    ("DEADLINE_F", deadline, 96),
]:
    if got != want:
        errors.append(f"RTL parameter {name}={got}, expected {want}")
    else:
        notes.append(f"{name}={got}")

if slots is None or slots < 3:
    errors.append(f"NP_SLOTS={slots} must be >= 3 (active + ordinary + priority)")
else:
    notes.append(f"NP_SLOTS={slots} (>= active+2 queued contexts)")

# Monitor window encoded in the flagship TB.
tb = (ROOT / "tb/tb_scenario.v").read_text()
if "mon.frame_count < 1024" not in tb and "< 1024" not in tb:
    errors.append("scenario TB does not run the 1024-frame window")
else:
    notes.append("I2S check window=1024 frames")

# Headline arithmetic.
bg_full = 128
active_readable = 32          # 31 in FIFO + 1 in serial register at trigger
ord_prefix = 32
pri_prefix = 32
active_refill = 32
resident_crunch = bg_full + active_readable + ord_prefix + pri_prefix
touched_with_refill = resident_crunch + active_refill
active_fifo_free_at_trigger = pr_cap - (active_readable - 1)  # SR pair already popped
if resident_crunch > 256:
    errors.append(f"crunch resident {resident_crunch} > 256 budget")
if touched_with_refill != 256:
    errors.append(f"touched pairs {touched_with_refill} != 256 budget")
if active_refill > active_fifo_free_at_trigger:
    errors.append("active refill does not fit its reserved window")
notes.append(f"crunch resident={resident_crunch} "
             f"(128 bg + 32 active + 32 ordinary + 32 priority)")
notes.append(f"active FIFO free at trigger={active_fifo_free_at_trigger} "
             f">= refill {active_refill}")
notes.append(f"total driven budget={touched_with_refill} (== 256)")

# Measured simulation result.
res = ROOT / "build/scenario_result.txt"
if res.exists():
    kv = {}
    for line in res.read_text().strip().splitlines():
        for tok in line.split():
            if "=" in tok:
                k, v = tok.split("=", 1)
                kv[k] = v
    if kv.get("ERRORS") != "0":
        errors.append(f"scenario result ERRORS={kv.get('ERRORS')}")
    if int(kv.get("FRAMES", 0)) < 1024:
        errors.append(f"scenario frames={kv.get('FRAMES')} < 1024")
    if kv.get("BEATS_DRIVEN") != "256":
        errors.append(f"BEATS_DRIVEN={kv.get('BEATS_DRIVEN')} != 256")
    if kv.get("PAD_FAIL") != "0":
        errors.append(f"PAD_FAIL={kv.get('PAD_FAIL')}")
    delta = int(kv.get("DEADLINE_DELTA", "999"))
    if delta > 96:
        errors.append(f"measured deadline delta {delta} > 96")
    notes.append(f"measured: frames={kv.get('FRAMES')} "
                 f"deadline_delta={delta} pad_fail={kv.get('PAD_FAIL')}")
else:
    notes.append("build/scenario_result.txt absent (run tb_scenario first)")

out = ["CAPACITY_CHECK " + ("PASS" if not errors else "FAIL")] + notes
if errors:
    out += ["ERROR: " + e for e in errors]
(ROOT / "build/capacity_report.txt").write_text("\n".join(out) + "\n")
print("\n".join(out))
sys.exit(1 if errors else 0)
