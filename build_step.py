"""Generate and validate the STEP-only manifold deliverable."""

from pathlib import Path

from manifold import build
from build123d import export_step


manifold, flange = build()
output = Path("build/manifold.step")
output.parent.mkdir(parents=True, exist_ok=True)
if not export_step(manifold, output):
    raise RuntimeError("STEP export failed")
print(
    f"Wrote {output.resolve()} | valid={manifold.is_valid} "
    f"solids={len(manifold.solids())} volume={manifold.volume:.1f} mm^3"
)
print(
    f"Flange retained={flange.part.volume:.6f} mm^3 | "
    f"ports={flange.ports} | rear Z={flange.rear_z:.3f}"
)
