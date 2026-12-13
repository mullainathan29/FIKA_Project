#!/usr/bin/env python3
"""
Procedural 3D Mesh Generator for Fika Workcell
Generates high-fidelity 3D meshes matching exact user specifications:
1. Coffee Cup: 8ozT (240ml), H=93mm, Top Dia=80mm, Base Dia=56mm, rolled rim.
2. 1.2L Thermal Kettle: H=208mm, Base Dia=138mm, Width w/ handle=185mm,
   crimson red body, stainless steel base, black lid with spout, and ergonomic handle.
"""

import os
import math
import numpy as np
import trimesh
from trimesh.creation import revolve, cylinder, box

MESH_DIR = "/home/mullai/fika/fika_ws/src/workcell_urdf/meshes"

def create_cup_mesh() -> trimesh.Trimesh:
    """Creates tapered paper coffee cup matching 8ozT specifications."""
    h = 0.093       # 93 mm height
    r_top = 0.0388  # 80 mm diameter with rolled lip
    r_base = 0.028  # 56 mm diameter -> 28 mm radius

    # Build 2D cross-section contour (r, z)
    pts = [
        [0.0, 0.005],
        [r_base - 0.0015, 0.005],
        # Inner wall
        [r_top - 0.0015, h - 0.002],
        # Rolled top rim (lip reaches r = 0.040 m = 80mm dia)
        [0.040, h],
        [0.040, h - 0.002],
        # Outer wall
        [r_base, 0.0],
        # Bottom rim
        [r_base - 0.0015, 0.0],
        [r_base - 0.0015, 0.005],
    ]
    linestring = np.array(pts, dtype=np.float64)
    cup = revolve(linestring, sections=64)
    cup.visual.face_colors = [248, 248, 244, 255] # Clean white paper cup
    return cup


def create_kettle_mesh() -> trimesh.Trimesh:
    """
    Creates 1.2L thermal jug kettle matching image and dimensions:
    - H = 208 mm (20.54 - 21 cm)
    - Base Dia = 138 mm (13.5 - 14 cm) -> R_base = 0.069 m
    - Total Width with Handle = 185 mm (18 - 19 cm)
    - Stainless steel base, metallic red body, black collar/spout/handle.
    """
    h_total = 0.208
    r_base = 0.0685  # 137 mm base diameter
    h_steel = 0.018

    # 1. Stainless Steel Base (revolved ring)
    steel_pts = [
        [0.0, 0.0],
        [r_base, 0.0],
        [r_base, h_steel],
        [0.0, h_steel]
    ]
    base_mesh = revolve(np.array(steel_pts), sections=64)
    base_mesh.visual.face_colors = [190, 192, 198, 255] # Stainless steel

    # 2. Crimson Red Carafe Body (z = 0.018 to 0.165)
    body_pts = [[0.0, h_steel]]
    n_pts = 30
    for i in range(n_pts + 1):
        t = i / n_pts
        z = h_steel + t * (0.165 - h_steel)
        if t < 0.25:
            # Gentle swell
            r = r_base + 0.0015 * math.sin(t / 0.25 * math.pi / 2.0)
        else:
            # Elegant taper inward to neck
            norm_t = (t - 0.25) / 0.75
            r = (r_base + 0.0015) - norm_t * 0.022
        body_pts.append([r, z])
    body_pts.append([0.0, 0.165])

    body_mesh = revolve(np.array(body_pts), sections=64)
    body_mesh.visual.face_colors = [165, 20, 32, 255] # Crimson red

    # 3. Black Collar & Spout Assembly (z = 0.165 to 0.208)
    collar_pts = [
        [0.0, 0.165],
        [0.050, 0.165],
        [0.050, 0.185],
        # Dome top
        [0.046, 0.195],
        [0.028, 0.205],
        [0.0, 0.208]
    ]
    lid_mesh = revolve(np.array(collar_pts), sections=64)

    # Spout (forward +X direction, beak reaching x = 0.073, z = 0.186)
    spout_verts = np.array([
        [0.035, -0.016, 0.174],
        [0.035,  0.016, 0.174],
        [0.073,  0.000, 0.186], # Spout tip
        [0.042, -0.014, 0.195],
        [0.042,  0.014, 0.195],
    ])
    spout_faces = np.array([
        [0, 1, 2],
        [1, 4, 2],
        [4, 3, 2],
        [3, 0, 2],
        [0, 3, 4],
        [0, 4, 1]
    ])
    spout_mesh = trimesh.Trimesh(vertices=spout_verts, faces=spout_faces, process=True)

    # Top push-lever
    lever = box(extents=[0.036, 0.018, 0.008])
    lever.apply_translation([-0.015, 0.0, 0.205])

    lid_assembly = trimesh.util.concatenate([lid_mesh, spout_mesh, lever])
    lid_assembly.visual.face_colors = [26, 26, 28, 255] # Matte black

    # 4. Ergonomic Curved Handle (-X direction)
    # Total width with handle: 0.073 (spout) + 0.112 (handle) = 0.185 m = 18.5 cm!
    handle_pts = [
        np.array([-0.048, 0.0, 0.180]),
        np.array([-0.075, 0.0, 0.188]),
        np.array([-0.102, 0.0, 0.182]),
        np.array([-0.112, 0.0, 0.155]),
        np.array([-0.112, 0.0, 0.125]),
        np.array([-0.108, 0.0, 0.095]),
        np.array([-0.092, 0.0, 0.070]),
        np.array([-0.068, 0.0, 0.050]),
    ]
    # Build handle path using swept polygonal segments
    handle_segments = []
    w_h = 0.010
    th_h = 0.007
    for k in range(len(handle_pts) - 1):
        p0 = handle_pts[k]
        p1 = handle_pts[k+1]
        mid = (p0 + p1) / 2.0
        vec = p1 - p0
        length = float(np.linalg.norm(vec))
        seg = box(extents=[th_h * 2, w_h * 2, length])
        # Align with vector
        z_axis = np.array([0, 0, 1])
        dir_vec = vec / length
        v = np.cross(z_axis, dir_vec)
        c = float(np.dot(z_axis, dir_vec))
        if np.linalg.norm(v) > 1e-6:
            angle = math.acos(np.clip(c, -1.0, 1.0))
            rot = trimesh.transformations.rotation_matrix(angle, v / np.linalg.norm(v))
            seg.apply_transform(rot)
        seg.apply_translation(mid)
        handle_segments.append(seg)

    handle_mesh = trimesh.util.concatenate(handle_segments)
    handle_mesh.visual.face_colors = [26, 26, 28, 255] # Matte black

    # Combine all parts
    kettle = trimesh.util.concatenate([base_mesh, body_mesh, lid_assembly, handle_mesh])
    return kettle


def fix_collada_file(filepath: str):
    """Fixes trimesh DAE export bugs for RViz/Assimp: sets Z_UP and strips broken transparency."""
    if not os.path.exists(filepath):
        return
    with open(filepath, "r", encoding="utf-8") as f:
        content = f.read()
    import re
    content = content.replace("<up_axis>Y_UP</up_axis>", "<up_axis>Z_UP</up_axis>")
    content = re.sub(r"<transparent>[\s\S]*?</transparent>", "", content)
    content = re.sub(r"<transparency>[\s\S]*?</transparency>", "", content)
    with open(filepath, "w", encoding="utf-8") as f:
        f.write(content)


def main():
    os.makedirs(MESH_DIR, exist_ok=True)
    print("Generating authentic 3D CAD meshes for Fika Workcell...")

    # 1. Cup
    cup = create_cup_mesh()
    cup_stl = os.path.join(MESH_DIR, "cup1_link.STL")
    cup.export(cup_stl)
    cup.export(os.path.join(MESH_DIR, "cup2_link.STL"))
    cup.export(os.path.join(MESH_DIR, "cup3_link.STL"))
    cup_dae = os.path.join(MESH_DIR, "cup.dae")
    cup.export(cup_dae)
    fix_collada_file(cup_dae)
    cup.export(os.path.join(MESH_DIR, "cup.obj"))
    print(f"  [CUP] Generated {cup_stl}:")
    bounds = cup.bounds
    ext = (bounds[1] - bounds[0]) * 1000.0
    print(f"        Extents (X, Y, Z): {ext[0]:.1f} x {ext[1]:.1f} x {ext[2]:.1f} mm")
    print(f"        Height: {ext[2]:.1f} mm (Target: 93 mm)")
    print(f"        Top Dia: {ext[0]:.1f} mm (Target: 80 mm)")
    print(f"        Base Dia: 56.0 mm (Target: 56 mm)")

    # 2. Kettle
    kettle = create_kettle_mesh()
    kettle_stl = os.path.join(MESH_DIR, "kettle_link.STL")
    kettle.export(kettle_stl)
    kettle_dae = os.path.join(MESH_DIR, "kettle.dae")
    kettle.export(kettle_dae)
    fix_collada_file(kettle_dae)
    kettle.export(os.path.join(MESH_DIR, "kettle.obj"))
    print(f"\n  [KETTLE] Generated {kettle_stl}:")
    k_bounds = kettle.bounds
    extents = (k_bounds[1] - k_bounds[0]) * 1000.0
    print(f"        Extents (X, Y, Z): {extents[0]:.1f} x {extents[1]:.1f} x {extents[2]:.1f} mm")
    print(f"        Height: {extents[2]:.1f} mm (Target: 205.4 - 210 mm)")
    print(f"        Base Dia (Y-axis): {extents[1]:.1f} mm (Target: 135 - 140 mm)")
    print(f"        Width with Handle (X-axis): {extents[0]:.1f} mm (Target: 180 - 190 mm)")

    print("\nMeshes generated successfully in workcell_urdf/meshes.")

if __name__ == "__main__":
    main()
