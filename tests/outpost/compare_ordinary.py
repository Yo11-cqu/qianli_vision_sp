"""Compare deterministic public-API outputs with an exported baseline checkout."""
import math
import subprocess
import sys

def values(executable, config):
    result = subprocess.run([executable, config], check=True, text=True, capture_output=True)
    rows = [float(line[6:]) for line in result.stdout.splitlines() if line.startswith("VALUE ")]
    if not rows or not all(math.isfinite(v) for v in rows):
        raise RuntimeError("Probe did not produce finite data")
    return rows

before, after = (values(executable, sys.argv[3]) for executable in sys.argv[1:3])
if len(before) != len(after):
    raise AssertionError(f"Output count changed: {len(before)} vs {len(after)}")
differences = [(i, old, new) for i, (old, new) in enumerate(zip(before, after))
               if not math.isclose(old, new, rel_tol=1e-10, abs_tol=1e-10)]
if differences:
    raise AssertionError(f"{len(differences)} values changed; first: {differences[:5]}")
print(f"PASS: {len(before)} ordinary-target state/covariance/aim/Planner values agree (1e-10)")
