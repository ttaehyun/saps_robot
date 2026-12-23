#!/usr/bin/env python3
"""Generate 12 diverse 3D natural stone/pebble/cobble USD assets via half-space polyhedron sculpting."""

from __future__ import annotations

import json
import math
from pathlib import Path
import random

OUT_DIR = Path(__file__).resolve().parents[1] / "assets" / "stones"

# (name, size_xyz_m [narrow_x, long_y, height_z], num_facets, irregularity, rgb_color, description)
STONE_SPECS = [
    ("stone_00", (0.026, 0.044, 0.020), 34, 0.10, (0.58, 0.54, 0.48), "flat_river_pebble"),
    ("stone_01", (0.028, 0.056, 0.028), 26, 0.16, (0.48, 0.49, 0.51), "elongated_granite"),
    ("stone_02", (0.032, 0.036, 0.034), 16, 0.22, (0.28, 0.29, 0.31), "angular_basalt"),
    ("stone_03", (0.022, 0.027, 0.022), 38, 0.08, (0.72, 0.63, 0.49), "small_round_pebble"),
    ("stone_04", (0.024, 0.052, 0.021), 22, 0.18, (0.40, 0.43, 0.47), "oblong_slate"),
    ("stone_05", (0.028, 0.038, 0.038), 18, 0.20, (0.56, 0.41, 0.34), "tall_quarry_rock"),
    ("stone_06", (0.034, 0.048, 0.024), 32, 0.12, (0.68, 0.64, 0.56), "wide_limestone_cobble"),
    ("stone_07", (0.025, 0.046, 0.030), 15, 0.24, (0.44, 0.47, 0.42), "jagged_wedge_stone"),
    ("stone_08", (0.024, 0.031, 0.025), 30, 0.12, (0.64, 0.65, 0.67), "compact_quartz_pebble"),
    ("stone_09", (0.021, 0.058, 0.026), 24, 0.15, (0.42, 0.35, 0.29), "long_narrow_stone"),
    ("stone_10", (0.033, 0.042, 0.035), 20, 0.19, (0.52, 0.50, 0.47), "chunky_field_stone"),
    ("stone_11", (0.027, 0.045, 0.028), 28, 0.16, (0.62, 0.52, 0.39), "ochre_creek_stone"),
]


def dot(a: tuple[float, float, float], b: tuple[float, float, float]) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a: tuple[float, float, float], b: tuple[float, float, float]) -> tuple[float, float, float]:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def sub(a: tuple[float, float, float], b: tuple[float, float, float]) -> tuple[float, float, float]:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def solve_3_planes(
    p1: tuple[tuple[float, float, float], float],
    p2: tuple[tuple[float, float, float], float],
    p3: tuple[tuple[float, float, float], float],
) -> tuple[float, float, float] | None:
    """Intersect three planes n_i . x = d_i via Cramer's rule."""
    n1, d1 = p1
    n2, d2 = p2
    n3, d3 = p3
    c23 = cross(n2, n3)
    det = dot(n1, c23)
    if abs(det) < 1e-7:
        return None
    c31 = cross(n3, n1)
    c12 = cross(n1, n2)
    x = (d1 * c23[0] + d2 * c31[0] + d3 * c12[0]) / det
    y = (d1 * c23[1] + d2 * c31[1] + d3 * c12[1]) / det
    z = (d1 * c23[2] + d2 * c31[2] + d3 * c12[2]) / det
    return (x, y, z)


def sculpt_rock_polyhedron(
    rng: random.Random,
    target_size: tuple[float, float, float],
    num_facets: int,
    irregularity: float,
) -> tuple[list[tuple[float, float, float]], list[list[int]]]:
    """Build a watertight convex rock mesh scaled to exact bounding box target_size."""
    planes: list[tuple[tuple[float, float, float], float]] = [
        ((0.0, 0.0, -1.0), 0.88),  # Stable flat-ish bottom facet
        ((0.0, 0.0, 1.0), 0.92),
    ]
    golden = math.pi * (3.0 - math.sqrt(5.0))
    for i in range(num_facets):
        y = 1.0 - (2.0 * (i + 0.5) / num_facets)
        r = math.sqrt(max(0.0, 1.0 - y * y))
        theta = golden * i + rng.uniform(-0.18, 0.18)
        nx = r * math.cos(theta)
        nz = r * math.sin(theta)
        ny = y
        norm = math.sqrt(nx * nx + ny * ny + nz * nz)
        n = (nx / norm, ny / norm, nz / norm)
        d = 1.0 + rng.uniform(-irregularity, irregularity)
        planes.append((n, d))

    # Enumerate feasible vertices (n_k . x <= d_k for all k)
    m = len(planes)
    raw_verts: list[tuple[float, float, float]] = []
    for i in range(m):
        for j in range(i + 1, m):
            for k in range(j + 1, m):
                pt = solve_3_planes(planes[i], planes[j], planes[k])
                if pt is None:
                    continue
                if all(dot(n, pt) <= d + 1e-5 for n, d in planes):
                    if not any(math.dist(pt, q) < 1e-4 for q in raw_verts):
                        raw_verts.append(pt)

    # Center and normalize bounding box exactly to target_size (sx, sy, sz)
    xs = [v[0] for v in raw_verts]
    ys = [v[1] for v in raw_verts]
    zs = [v[2] for v in raw_verts]
    cx = 0.5 * (min(xs) + max(xs))
    cy = 0.5 * (min(ys) + max(ys))
    cz = 0.5 * (min(zs) + max(zs))
    span_x = max(xs) - min(xs)
    span_y = max(ys) - min(ys)
    span_z = max(zs) - min(zs)

    sx, sy, sz = target_size
    verts = [
        (
            (v[0] - cx) * (sx / span_x),
            (v[1] - cy) * (sy / span_y),
            (v[2] - cz) * (sz / span_z),
        )
        for v in raw_verts
    ]

    # Build CCW polygon faces per active plane (prioritized on original unscaled coords)
    faces: list[list[int]] = []
    for n, d in planes:
        on_plane = [idx for idx, rv in enumerate(raw_verts) if abs(dot(n, rv) - d) < 2e-4]
        if len(on_plane) < 3:
            continue
        # Local 2D basis (u, v) on plane with outward normal n
        ref = (1.0, 0.0, 0.0) if abs(n[0]) < 0.8 else (0.0, 1.0, 0.0)
        u_raw = cross(n, ref)
        u_len = math.sqrt(dot(u_raw, u_raw))
        u = (u_raw[0] / u_len, u_raw[1] / u_len, u_raw[2] / u_len)
        v_vec = cross(n, u)

        pts_plane = [raw_verts[idx] for idx in on_plane]
        pc = (
            sum(p[0] for p in pts_plane) / len(pts_plane),
            sum(p[1] for p in pts_plane) / len(pts_plane),
            sum(p[2] for p in pts_plane) / len(pts_plane),
        )
        on_plane.sort(key=lambda idx: math.atan2(dot(sub(raw_verts[idx], pc), v_vec), dot(sub(raw_verts[idx], pc), u)))

        # Verify outward normal after positive scaling
        p0, p1, p2 = verts[on_plane[0]], verts[on_plane[1]], verts[on_plane[2]]
        fn = cross(sub(p1, p0), sub(p2, p0))
        if dot(fn, p0) < 0.0:
            on_plane.reverse()

        # Triangulate fan for clean convex hull & rendering
        for t in range(1, len(on_plane) - 1):
            faces.append([on_plane[0], on_plane[t], on_plane[t + 1]])

    return verts, faces


def write_stone_usda(
    out_path: Path,
    size_xyz: tuple[float, float, float],
    verts: list[tuple[float, float, float]],
    tris: list[list[int]],
    rgb: tuple[float, float, float],
    mass_kg: float,
) -> None:
    hx, hy, hz = size_xyz[0] * 0.5, size_xyz[1] * 0.5, size_xyz[2] * 0.5
    pts_str = ", ".join(f"({v[0]:.6f}, {v[1]:.6f}, {v[2]:.6f})" for v in verts)
    counts_str = ", ".join("3" for _ in tris)
    indices_str = ", ".join(f"{t[0]}, {t[1]}, {t[2]}" for t in tris)

    usda = f"""#usda 1.0
(
    defaultPrim = "Stone"
    metersPerUnit = 1
    kilogramsPerUnit = 1
    upAxis = "Z"
)

def Xform "Stone" (
    prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI", "PhysxRigidBodyAPI"]
    customData = {{
        double3 saps_size_xyz = ({size_xyz[0]:.5f}, {size_xyz[1]:.5f}, {size_xyz[2]:.5f})
    }}
)
{{
    float physics:mass = {mass_kg:.5f}
    int physxRigidBody:solverPositionIterationCount = 16
    int physxRigidBody:solverVelocityIterationCount = 1
    float physxRigidBody:maxDepenetrationVelocity = 1.0

    def Material "RockVisualMat"
    {{
        token outputs:surface.connect = </Stone/RockVisualMat/Shader.outputs:surface>
        def Shader "Shader"
        {{
            uniform token info:id = "UsdPreviewSurface"
            color3f inputs:diffuseColor = ({rgb[0]:.3f}, {rgb[1]:.3f}, {rgb[2]:.3f})
            float inputs:roughness = 0.88
            float inputs:metallic = 0.02
            token outputs:surface
        }}
    }}

    def Material "RockPhysicsMat" (
        prepend apiSchemas = ["PhysicsMaterialAPI", "PhysxMaterialAPI"]
    )
    {{
        float physics:staticFriction = 0.95
        float physics:dynamicFriction = 0.80
        float physics:restitution = 0.02
        token physxMaterial:frictionCombineMode = "multiply"
        token physxMaterial:restitutionCombineMode = "min"
    }}

    def Mesh "RockMesh" (
        prepend apiSchemas = ["MaterialBindingAPI", "PhysicsCollisionAPI", "PhysicsMeshCollisionAPI", "PhysxCollisionAPI"]
    )
    {{
        float3[] extent = [({-hx:.5f}, {-hy:.5f}, {-hz:.5f}), ({hx:.5f}, {hy:.5f}, {hz:.5f})]
        int[] faceVertexCounts = [{counts_str}]
        int[] faceVertexIndices = [{indices_str}]
        point3f[] points = [{pts_str}]
        uniform token subdivisionScheme = "none"
        uniform token physics:approximation = "convexHull"
        float physxCollision:contactOffset = 0.002
        float physxCollision:restOffset = 0.0
        rel material:binding = </Stone/RockVisualMat>
        rel material:binding:physics = </Stone/RockPhysicsMat>
    }}
}}
"""
    out_path.write_text(usda, encoding="utf-8")


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    rng = random.Random(20261203)
    meta = []
    for name, size_xyz, n_facets, irreg, rgb, desc in STONE_SPECS:
        verts, tris = sculpt_rock_polyhedron(rng, size_xyz, n_facets, irreg)
        # Approximate rock mass (~0.58 fill factor of bounding box * 2400 kg/m^3 granite/limestone density)
        vol_approx = size_xyz[0] * size_xyz[1] * size_xyz[2] * 0.58
        mass_kg = max(0.030, round(vol_approx * 2400.0, 4))
        usd_file = OUT_DIR / f"{name}.usda"
        write_stone_usda(usd_file, size_xyz, verts, tris, rgb, mass_kg)
        meta.append(
            {
                "name": name,
                "description": desc,
                "usd_file": usd_file.name,
                "size_xyz": list(size_xyz),
                "mass_kg": mass_kg,
                "num_verts": len(verts),
                "num_tris": len(tris),
            }
        )
        print(
            f"  Created {usd_file.name}: {desc:22s} | size={tuple(round(x*1000,1) for x in size_xyz)} mm | "
            f"mass={mass_kg*1000:.0f}g | verts={len(verts)}, tris={len(tris)}"
        )

    (OUT_DIR / "stones_metadata.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
    print(f"Generated {len(meta)} natural stone USD assets in {OUT_DIR}")


if __name__ == "__main__":
    main()
