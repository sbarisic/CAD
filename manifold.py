"""One-piece four-runner manifold built around an immutable Corsa flange."""

from __future__ import annotations

from dataclasses import dataclass
import gc
from itertools import combinations
from math import pi
from pathlib import Path
from typing import Iterable

from build123d import (
    Align,
    Circle,
    Cone,
    Curve,
    Cylinder,
    GeomType,
    Part,
    Plane,
    Pos,
    SlotOverall,
    Sphere,
    Spline,
    Vector,
    export_step,
    import_step,
    loft,
    sweep,
)


@dataclass(frozen=True)
class Design:
    flange_path: Path = Path("corsa_flange.step")
    runner_outer_diameter: float = 42.4
    runner_wall: float = 3.0
    adapter_length: float = 40.0
    adapter_overlap: float = 0.2
    junction_z: float = 220.0
    trunk_end_z: float = 275.0
    vband_bore: float = 60.0
    vband_neck_outer: float = 67.2
    vband_outer: float = 76.2

    @property
    def runner_inner_diameter(self) -> float:
        return self.runner_outer_diameter - 2.0 * self.runner_wall


@dataclass(frozen=True)
class FlangeData:
    part: Part
    ports: tuple[tuple[float, float], ...]
    slot_width: float
    slot_height: float
    rear_z: float


def read_flange(design: Design) -> FlangeData:
    """Import and inspect the flange without applying any transform or Boolean."""

    flange = import_step(design.flange_path)
    if not flange.is_valid or len(flange.solids()) != 1:
        raise RuntimeError("corsa_flange.step must contain one valid solid")

    box = flange.bounding_box()
    rear_z = box.max.Z
    arcs: list[tuple[float, float, float]] = []
    for edge in flange.edges():
        if edge.geom_type != GeomType.CIRCLE:
            continue
        if abs(edge.length - pi * edge.radius) > 0.02:
            continue
        center = edge.center()
        if abs(center.Z - rear_z) < 0.01:
            arcs.append((center.X, center.Y, edge.radius))

    x_values = sorted({round(x, 6) for x, _, _ in arcs})
    radii = {round(radius, 6) for _, _, radius in arcs}
    if len(x_values) != 8 or len(radii) != 1:
        raise RuntimeError("Expected four rounded slots in the supplied flange")

    radius = radii.pop()
    ports = tuple(
        ((x_values[index] + x_values[index + 1]) / 2.0, 0.0)
        for index in range(0, 8, 2)
    )
    widths = [
        x_values[index + 1] - x_values[index]
        for index in range(0, 8, 2)
    ]
    return FlangeData(
        part=flange,
        ports=ports,
        slot_width=sum(widths) / len(widths),
        slot_height=2.0 * radius,
        rear_z=rear_z,
    )


def _plane(x: float, y: float, z: float) -> Plane:
    return Plane(
        origin=(x, y, z),
        x_dir=(1.0, 0.0, 0.0),
        z_dir=(0.0, 0.0, 1.0),
    )


def _adapter(
    center: tuple[float, float],
    flange: FlangeData,
    design: Design,
    *,
    inner: bool,
) -> Part:
    """Transition the exact flange opening into a centerline-based round tube."""

    x, y = center
    start_z = flange.rear_z - design.adapter_overlap
    end_z = flange.rear_z + design.adapter_length
    rear_z = flange.rear_z
    hidden_bond_z = rear_z - design.adapter_overlap / 2.0
    wall_start_z = rear_z + 3.0
    slot_end_z = rear_z + design.adapter_length * 0.35
    round_start_z = end_z - 10.0
    source_opening_width = flange.slot_width + flange.slot_height
    if inner:
        inset = 2.0 * design.runner_wall
        return loft(
            [
                _plane(x, y, start_z)
                * SlotOverall(source_opening_width, flange.slot_height),
                _plane(x, y, hidden_bond_z)
                * SlotOverall(source_opening_width, flange.slot_height),
                _plane(x, y, rear_z)
                * SlotOverall(
                    flange.slot_width - 0.2,
                    flange.slot_height - 0.2,
                ),
                _plane(x, y, wall_start_z)
                * SlotOverall(
                    flange.slot_width - inset,
                    flange.slot_height - inset,
                ),
                _plane(x, y, slot_end_z)
                * SlotOverall(
                    flange.slot_width - inset,
                    flange.slot_height - inset,
                ),
                _plane(x, y, round_start_z)
                * Circle(design.runner_inner_diameter / 2.0),
                _plane(x, y, end_z)
                * Circle(design.runner_inner_diameter / 2.0),
            ],
            ruled=True,
        )

    hidden_overlap = 0.2
    return loft(
        [
            _plane(x, y, start_z)
            * SlotOverall(source_opening_width, flange.slot_height),
            _plane(x, y, hidden_bond_z)
            * SlotOverall(
                source_opening_width + hidden_overlap,
                flange.slot_height + hidden_overlap,
            ),
            _plane(x, y, rear_z)
            * SlotOverall(flange.slot_width, flange.slot_height),
            _plane(x, y, slot_end_z)
            * SlotOverall(flange.slot_width, flange.slot_height),
            _plane(x, y, round_start_z)
            * Circle(design.runner_outer_diameter / 2.0),
            _plane(x, y, end_z)
            * Circle(design.runner_outer_diameter / 2.0),
        ],
        ruled=True,
    )


def _runner_paths(flange: FlangeData, design: Design) -> list[Spline]:
    mid_x = sum(x for x, _ in flange.ports) / len(flange.ports)
    lane_y = (-75.0, -25.0, 25.0, 75.0)
    paths: list[Spline] = []
    for index, ((x, y), lane) in enumerate(zip(flange.ports, lane_y, strict=True)):
        side = -1.0 if index < 2 else 1.0
        start = Vector(x, y, flange.rear_z + design.adapter_length - 3.0)
        approach = Vector(
            x + (mid_x - x) * 0.72,
            side * 35.0,
            192.0,
        )
        paths.append(
            Spline(
                start,
                Vector(x, lane * 0.55, 82.0),
                Vector(x, lane, 125.0),
                Vector(x + (mid_x - x) * 0.30, lane, 155.0),
                approach,
                Vector(mid_x, 0.0, design.junction_z),
            )
        )
    return paths


def _thicken_centerline(path: Curve, design: Design) -> Part:
    """Sweep one annular wall along exactly one runner centerline."""

    section_plane = path ^ 0.0
    annulus = (
        section_plane * Circle(design.runner_outer_diameter / 2.0)
        - section_plane * Circle(design.runner_inner_diameter / 2.0)
    )
    runner = sweep(annulus, path=path)
    if not runner.is_valid or len(runner.solids()) != 1:
        raise RuntimeError(
            "Centerline thickening did not produce one runner solid: "
            f"valid={runner.is_valid}, solids={len(runner.solids())}, "
            f"volume={runner.volume:.3f}"
        )
    return runner


def _runner_socket(
    center: tuple[float, float],
    flange: FlangeData,
    design: Design,
) -> Part:
    """Create a coaxial annular overlap between an adapter and its runner."""

    x, y = center
    start_z = flange.rear_z + design.adapter_length - 10.0
    height = 25.0
    outer = _cylinder_z(
        x,
        y,
        start_z,
        design.runner_outer_diameter / 2.0,
        height,
    )
    inner = _cylinder_z(
        x,
        y,
        start_z - 0.1,
        design.runner_inner_diameter / 2.0,
        height + 0.2,
    )
    socket = outer - inner
    if not socket.is_valid:
        socket = socket.clean()
    if not socket.is_valid or len(socket.solids()) != 1:
        raise RuntimeError("Runner socket did not produce one valid annular solid")
    return socket


def _cylinder_z(x: float, y: float, z: float, radius: float, height: float) -> Part:
    return Pos(x, y, z) * Cylinder(
        radius,
        height,
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    )


def _join(base: Part, additions: Iterable[Part], label: str) -> Part:
    result = base
    for index, addition in enumerate(additions, start=1):
        previous_volume = result.volume
        addition_volume = addition.volume
        joined = result.fuse(addition)
        if not joined.is_valid:
            joined = joined.clean()
        if (
            not joined.is_valid
            or len(joined.solids()) != 1
            or joined.volume <= max(previous_volume, addition_volume) + 100.0
        ):
            raise RuntimeError(
                f"{label} {index} did not fuse into one solid; "
                f"solids={len(joined.solids())}, "
                f"distance={result.distance_to(addition):.6f}, "
                f"addition_valid={addition.is_valid}, volume={joined.volume:.3f}, "
                f"previous={previous_volume:.3f}, addition={addition_volume:.3f}"
            )
        result = joined
    return result


def _cut(base: Part, cutter: Part, label: str) -> Part:
    before = base.volume
    result = base - cutter
    if not result.is_valid:
        result = result.clean()
    if not result.is_valid or len(result.solids()) != 1:
        raise RuntimeError(
            f"{label} did not leave one valid solid: "
            f"valid={result.is_valid}, solids={len(result.solids())}, "
            f"removed={before - result.volume:.3f}"
        )
    if before - result.volume <= 1.0:
        raise RuntimeError(f"{label} removed no material")
    return result


def _check_early_clearance(paths: list[Spline], design: Design) -> None:
    for parameter in (0.10, 0.20, 0.30, 0.40, 0.50):
        points = [path @ parameter for path in paths]
        for first, second in combinations(range(4), 2):
            if (points[first] - points[second]).length < design.runner_outer_diameter:
                raise RuntimeError("Runner centrelines intersect before the junction")


def build(design: Design = Design()) -> tuple[Part, FlangeData]:
    print("Reading untouched flange", flush=True)
    flange = read_flange(design)
    paths = _runner_paths(flange, design)
    _check_early_clearance(paths, design)
    mid_x = sum(x for x, _ in flange.ports) / len(flange.ports)

    print("Thickening four runner centerlines", flush=True)
    thickened_runners = [_thicken_centerline(path, design) for path in paths]
    trunk_start = design.junction_z - 12.0
    trunk = _cylinder_z(
        mid_x,
        0.0,
        trunk_start,
        design.runner_outer_diameter / 2.0,
        design.trunk_end_z - trunk_start,
    )
    taper = Pos(mid_x, 0.0, design.trunk_end_z - 10.0) * Cone(
        design.runner_outer_diameter / 2.0,
        design.vband_neck_outer / 2.0,
        20.0,
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    )
    neck = _cylinder_z(mid_x, 0.0, design.trunk_end_z + 10.0, design.vband_neck_outer / 2.0, 15.0)
    vband = Pos(mid_x, 0.0, design.trunk_end_z + 25.0) * Cone(
        design.vband_neck_outer / 2.0,
        design.vband_outer / 2.0,
        5.0,
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    )
    junction = Pos(mid_x, 0.0, design.junction_z) * Sphere(
        design.runner_outer_diameter / 2.0 + 4.0
    )
    print("Joining runners at the common node", flush=True)
    tree_outer = _join(
        junction,
        [*thickened_runners, trunk, taper, neck, vband],
        "tree exterior",
    )
    del thickened_runners, junction, trunk, taper, neck, vband
    gc.collect()

    outlet_bore = _cylinder_z(
        mid_x,
        0.0,
        design.junction_z - 16.0,
        design.runner_inner_diameter / 2.0,
        design.trunk_end_z - design.junction_z + 6.0,
    )
    outlet_taper = Pos(mid_x, 0.0, design.trunk_end_z - 12.0) * Cone(
        design.runner_inner_diameter / 2.0,
        design.vband_bore / 2.0,
        24.0,
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    )
    outlet_end = _cylinder_z(
        mid_x,
        0.0,
        design.trunk_end_z + 10.0,
        design.vband_bore / 2.0,
        21.0,
    )
    bore_junction = Pos(mid_x, 0.0, design.junction_z) * Sphere(
        design.runner_inner_diameter / 2.0 + 2.0
    )
    print("Opening the common node and outlet", flush=True)
    flow_passage = _join(
        bore_junction,
        [outlet_bore, outlet_taper, outlet_end],
        "flow passage",
    )
    tree = _cut(tree_outer, flow_passage, "complete flow passage")
    del tree_outer, flow_passage, bore_junction
    del outlet_bore, outlet_taper, outlet_end
    gc.collect()

    print("Building exact-size flange transitions", flush=True)
    adapter_shells: list[Part] = []
    for index, center in enumerate(flange.ports, start=1):
        outer = _adapter(center, flange, design, inner=False)
        inner = _adapter(center, flange, design, inner=True)
        shell = _cut(outer, inner, f"adapter bore {index}")
        adapter_shells.append(shell)

    print("Joining transitions without changing the flange", flush=True)
    manifold = _join(flange.part, adapter_shells, "flange adapter")
    del adapter_shells
    gc.collect()
    manifold = _join(manifold, [tree], "runner tree")
    for index, center in enumerate(flange.ports, start=1):
        manifold = _join(
            manifold,
            [_runner_socket(center, flange, design)],
            f"final runner socket {index}",
        )
    for index, (x, y) in enumerate(flange.ports, start=1):
        socket_start_z = flange.rear_z + design.adapter_length - 10.0
        socket_bore = _cylinder_z(
            x,
            y,
            socket_start_z - 0.1,
            design.runner_inner_diameter / 2.0,
            25.2,
        )
        manifold = _cut(
            manifold,
            socket_bore,
            f"final runner socket bore {index}",
        )
    manifold = manifold.clean()
    if not manifold.is_valid or len(manifold.solids()) != 1:
        raise RuntimeError("Final manifold is not one valid solid")

    retained = manifold & flange.part
    if retained is None or abs(retained.volume - flange.part.volume) > 0.01:
        raise RuntimeError("The imported flange lost geometry")
    return manifold, flange


def export(output: Path = Path("build/manifold.step")) -> Path:
    manifold, _ = build()
    output.parent.mkdir(parents=True, exist_ok=True)
    if not export_step(manifold, output):
        raise RuntimeError("STEP export failed")
    return output
