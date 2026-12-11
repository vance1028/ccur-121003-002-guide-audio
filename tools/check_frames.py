#!/usr/bin/env python3
"""Independent pin-schedule checker for tb_scenario output.

Parses build/frame_schedule.log (one CSV row per decoded I2S frame) and
verifies the headline encounter invariants without trusting the Verilog
scoreboard:
  * exactly 1024 frames numbered 0..1023;
  * every valid frame has L/R as the same encoded pair (R == ~L);
  * per-tag positions are strictly contiguous in frame order (no interleave
    or duplicate confirmed samples);
  * C0 (tag 1) plays 0..31, then sees silence frames while id=0x0200 stays
    selected, then plays refill 32..63;
  * canceled ordinary C1 (tag 2) never reaches the pins;
  * priority C2 (tag 3) plays 0..31 and starts within 96 frames of C0's
    last frame;
  * total distinct valid pairs is within the 256-pair test budget.
"""
import sys
from pathlib import Path

LOG = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("build/frame_schedule.log")
report = Path("build/frame_check.txt")

errors = []
lines = LOG.read_text().splitlines()
header = lines[0].split(",")
rows = []
for ln in lines[1:]:
    if not ln.strip():
        continue
    p = ln.split(",")
    rows.append(p)

if len(rows) != 1024:
    errors.append(f"frame count {len(rows)} != 1024")

by_tag = {}
c0_first_half = []
c0_silence = []
c0_refill = []
c0_last_fn = None
c2_first_fn = None
c2_rows = []
c1_rows = []
valid_count = 0

for p in rows:
    fn = int(p[0]); L = int(p[1], 16); R = int(p[2], 16)
    kind = p[3]
    if fn != len([r for r in rows if int(r[0]) < fn]):
        pass
    if kind == "SIL":
        src = int(p[6]); play_id = int(p[7], 16)
        if src == 2 and play_id == 0x0200:
            c0_silence.append(fn)
        continue
    tag = int(p[4]); pos = int(p[5]); src = int(p[6]); play_id = int(p[7], 16)
    valid_count += 1
    if (R & 0xFFFF) != ((~L) & 0xFFFF):
        errors.append(f"fn {fn}: L/R not complementary pair {L:04x}/{R:04x}")
    if (L & 0x8000) == 0:
        errors.append(f"fn {fn}: valid marker missing L={L:04x}")
    x = L & 0x7FFF
    dtag = (x >> 11) & 0xF
    dpos = x & 0x7FF
    if dtag != tag or dpos != pos:
        errors.append(f"fn {fn}: decoded tag/pos {dtag}/{dpos} != row {tag}/{pos}")
    seq = by_tag.setdefault(tag, [])
    if seq and pos != seq[-1] + 1:
        errors.append(f"fn {fn}: tag {tag} position jump {seq[-1]} -> {pos}")
    seq.append(pos)
    if tag == 1:
        if 0 <= pos <= 31:
            c0_first_half.append((fn, pos))
        if 32 <= pos <= 63:
            c0_refill.append((fn, pos))
        if pos == 63:
            c0_last_fn = fn
    if tag == 2:
        c1_rows.append(fn)
    if tag == 3:
        c2_rows.append((fn, pos))
        if pos == 0:
            c2_first_fn = fn

# Frame numbering contiguous
fns = [int(p[0]) for p in rows]
if fns != list(range(1024)):
    errors.append("frame numbers are not exactly 0..1023")

def positions(pairs):
    return [p for _, p in pairs]

if positions(c0_first_half) != list(range(32)):
    errors.append("C0 first window positions 0..31 not observed contiguously")
if positions(c0_refill) != list(range(32, 64)):
    errors.append("C0 refill positions 32..63 not observed contiguously")
if not c0_silence:
    errors.append("no C0 underrun silence frames observed on id 0x0200")
elif not (c0_first_half and c0_refill and
          min(c0_silence) > max(f for f, _ in c0_first_half) and
          max(c0_silence) < min(f for f, _ in c0_refill)):
    errors.append("C0 silence gap is not between first window and refill")
if c1_rows:
    errors.append(f"canceled C1 produced audio at frames {c1_rows[:5]}")
if positions(c2_rows) != list(range(32)):
    errors.append("C2 positions 0..31 not observed contiguously")
if c0_last_fn is None or c2_first_fn is None:
    errors.append("missing C0-last / C2-first markers")
else:
    delta = c2_first_fn - c0_last_fn
    if delta < 0:
        errors.append(f"C2 started before C0 last frame (delta {delta})")
    if delta > 96:
        errors.append(f"priority startup delta {delta} > 96 frames")
    print(f"96-beat bound: C0 last fn={c0_last_fn}, C2 first fn={c2_first_fn}, "
          f"delta={delta}")

if valid_count > 256:
    errors.append(f"valid decoded pairs {valid_count} exceed 256 budget")
print(f"frames=1024 valid_pairs={valid_count} "
      f"c0_silence_frames={len(c0_silence)} c1_frames={len(c1_rows)}")

report.write_text(
    "FRAME_CHECK " + ("PASS\n" if not errors else "FAIL\n") +
    "frames=1024 valid_pairs=%d c0_silence=%d deadline_delta=%s\n" % (
        valid_count, len(c0_silence),
        (c2_first_fn - c0_last_fn) if c0_last_fn is not None and c2_first_fn is not None else "NA") +
    ("\n".join(errors) + "\n" if errors else "")
)
print(report.read_text())
sys.exit(1 if errors else 0)
