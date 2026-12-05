"""Read-only git export for optional ordinary-target regression; never changes the checkout."""
from pathlib import Path
import subprocess
import sys

root = Path(__file__).resolve().parents[2]
out = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else root / "tests/outpost/build/baseline-source"
# Keep generated baselines under this suite, separate from historical evidence folders.
if root / "tests/outpost" not in out.parents:
    raise ValueError("Baseline destination must remain under tests/outpost")
ref = sys.argv[2] if len(sys.argv) > 2 else "HEAD"
paths = subprocess.check_output(
    ["git", "ls-tree", "-r", "--name-only", ref, "tasks/auto_aim", "tools", "io"],
    cwd=root, text=True).splitlines()
for relative in paths:
    path = out / relative
    if path.suffix not in {".hpp", ".h", ".cpp", ".c"}:
        continue
    data = subprocess.check_output(["git", "show", f"{ref}:{relative}"], cwd=root)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(data)
print(f"Exported {ref} sources for an ordinary-target baseline to {out}")
