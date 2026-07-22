"""Geometric acceptance checks for the generated STEP file."""

from hashlib import sha256
from pathlib import Path

from build123d import Align, Box, Cylinder, Pos, import_step

from manifold import Design, _adapter, read_flange


EXPECTED_FLANGE_SHA256 = (
    "2315c122e3a4b31663d72af5435eeda2c069ae059243201002a1ce4a84b8d5ce"
)

flange_path = Path("corsa_flange.step")
step_path = Path("build/manifold.step")
digest = sha256(flange_path.read_bytes()).hexdigest()
if digest != EXPECTED_FLANGE_SHA256:
    raise RuntimeError("The supplied flange file has changed")

design = Design()
source = read_flange(design)
manifold = import_step(step_path)
if not manifold.is_valid or len(manifold.solids()) != 1:
    raise RuntimeError("Generated STEP is not one valid solid")

retained = manifold & source.part
if retained is None or abs(retained.volume - source.part.volume) > 0.01:
    raise RuntimeError("Generated STEP does not retain the complete flange")

port_x, port_y = source.ports[0]
outer_adapter = _adapter(source.ports[0], source, design, inner=False)
measurement_z = source.rear_z + 1.0
measurement_slab = Pos(port_x - 50.0, port_y - 50.0, measurement_z) * Box(
    100.0,
    100.0,
    0.01,
    align=(Align.MIN, Align.MIN, Align.MIN),
)
adapter_section = outer_adapter & measurement_slab
section_box = adapter_section.bounding_box()
if abs(section_box.size.X - source.slot_width) > 0.001:
    raise RuntimeError("Adapter is wider than the flange port")
if abs(section_box.size.Y - source.slot_height) > 0.001:
    raise RuntimeError("Adapter is taller than the flange port")

front_slab = Pos(-100.0, -50.0, 0.0) * Box(
    400.0,
    100.0,
    source.rear_z - design.adapter_overlap,
    align=(Align.MIN, Align.MIN, Align.MIN),
)
source_front = source.part & front_slab
result_front = manifold & front_slab
if abs(source_front.volume - result_front.volume) > 0.01:
    raise RuntimeError("Runner geometry modifies the flange mating-side volume")

for index, (x, y) in enumerate(source.ports, start=1):
    opening_probe = Pos(x, y, -0.1) * Cylinder(
        source.slot_height / 2.0 - 0.5,
        source.rear_z + 0.2,
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    )
    obstruction = manifold & opening_probe
    if obstruction is not None and obstruction.volume > 0.01:
        raise RuntimeError(f"Port {index} is obstructed at the flange")

    joint_z = source.rear_z + design.adapter_length + 5.0
    joint_outer = Pos(x, y, joint_z) * Cylinder(
        design.runner_outer_diameter / 2.0,
        0.05,
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    )
    joint_inner = Pos(x, y, joint_z - 0.01) * Cylinder(
        design.runner_inner_diameter / 2.0,
        0.07,
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    )
    expected_wall = joint_outer - joint_inner
    missing_wall = expected_wall - manifold
    if missing_wall is not None and missing_wall.volume > 0.01:
        raise RuntimeError(
            f"Runner {index} has an open gap at its port socket: "
            f"missing={missing_wall.volume:.6f} mm^3"
        )
    blocked_bore = manifold & joint_inner
    if blocked_bore is not None and blocked_bore.volume > 0.01:
        raise RuntimeError(
            f"Runner {index} bore is obstructed at its port socket: "
            f"blocked={blocked_bore.volume:.6f} mm^3"
        )

outputs = [path.name for path in Path("build").iterdir() if path.is_file()]
if outputs != ["manifold.step"]:
    raise RuntimeError(f"Unexpected build outputs: {outputs}")

print(
    f"PASS: one valid solid; volume={manifold.volume:.1f} mm^3; "
    f"flange SHA-256={digest}; adapter={section_box.size.X:.3f} x "
    f"{section_box.size.Y:.3f} mm; four sealed sockets and open bores; "
    "front flange unchanged"
)
