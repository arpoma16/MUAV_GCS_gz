#!/usr/bin/env python3
"""Rebuild wind_turbine80m_static (SDF primitives) in Blender and export to GLB.

Usage:
    blender --background --python sdf_to_glb_wind_turbine.py -- [output.glb]

The link/collision poses and geometry sizes below are copied 1:1 from
models/wind_turbine80m_static/model.sdf. If that SDF changes, update these
constants to match.
"""
import math
import sys
import os

import bpy

# ---- parameters copied from model.sdf ----
TOWER_RADIUS = 1.5
TOWER_LENGTH = 80.0
TOWER_POSE = (0, 0, 40)  # x y z (no rotation)

NACELLE_SIZE = (6, 3, 3)
NACELLE_POSE = (0, 0, 81.5)

ROTOR_ORIGIN = (3, 0, 81.5)  # link 'rotor' pose, world frame

HUB_RADIUS = 1.0
HUB_LENGTH = 1.0
HUB_LOCAL_POSE = (0, 0, 0)
HUB_LOCAL_ROT = (0, 1.5708, 0)  # roll pitch yaw

BLADE_SIZE = (0.5, 1, 28.0)
BLADES_LOCAL = [
    # (pose xyz, rotation rpy)
    ((0, 0, 14), (0, 0, 0)),
    ((0, -12.12, -7), (2.0944, 0, 0)),
    ((0, 12.12, -7), (4.1888, 0, 0)),
]

GRAY_TOWER = (0.6, 0.6, 0.6, 1)
GRAY_NACELLE = (0.75, 0.75, 0.75, 1)
GRAY_HUB = (0.3, 0.3, 0.3, 1)
WHITE_BLADE = (0.65, 0.65, 0.65, 1)


def clear_scene():
    bpy.ops.object.select_all(action="SELECT")
    bpy.ops.object.delete(use_global=False)
    for block in (bpy.data.meshes, bpy.data.materials):
        for item in list(block):
            block.remove(item)


def srgb_to_linear(c):
    # SDF <ambient>/<diffuse> values are plain sRGB display values (as seen
    # in Gazebo/Ogre), but the Principled BSDF Base Color input expects
    # linear color. Without this conversion, e.g. 0.8 SDF-gray renders as
    # near-white (~0.91 perceived) instead of the mid-gray Gazebo shows.
    return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4


def make_material(name, rgba):
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    r, g, b, a = rgba
    bsdf.inputs["Base Color"].default_value = (
        srgb_to_linear(r), srgb_to_linear(g), srgb_to_linear(b), a
    )
    bsdf.inputs["Roughness"].default_value = 0.6
    return mat


def add_cylinder(name, radius, length, location, rotation, material):
    bpy.ops.mesh.primitive_cylinder_add(
        radius=radius, depth=length, location=location, rotation=rotation
    )
    obj = bpy.context.active_object
    obj.name = name
    obj.data.materials.append(material)
    return obj


def add_box(name, size, location, rotation, material):
    bpy.ops.mesh.primitive_cube_add(size=1, location=location, rotation=rotation)
    obj = bpy.context.active_object
    obj.name = name
    obj.scale = size
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    obj.data.materials.append(material)
    return obj


def world_pose(origin, local_pos, local_rot=(0, 0, 0)):
    ox, oy, oz = origin
    lx, ly, lz = local_pos
    return (ox + lx, oy + ly, oz + lz), local_rot


def build_turbine():
    mat_tower = make_material("tower_mat", GRAY_TOWER)
    mat_nacelle = make_material("nacelle_mat", GRAY_NACELLE)
    mat_hub = make_material("hub_mat", GRAY_HUB)
    mat_blade = make_material("blade_mat", WHITE_BLADE)

    add_cylinder("tower", TOWER_RADIUS, TOWER_LENGTH, TOWER_POSE, (0, 0, 0), mat_tower)

    add_box("nacelle", NACELLE_SIZE, NACELLE_POSE, (0, 0, 0), mat_nacelle)

    hub_loc, hub_rot = world_pose(ROTOR_ORIGIN, HUB_LOCAL_POSE, HUB_LOCAL_ROT)
    add_cylinder("rotor_hub", HUB_RADIUS, HUB_LENGTH, hub_loc, hub_rot, mat_hub)

    for i, (pos, rot) in enumerate(BLADES_LOCAL, start=1):
        loc, rotation = world_pose(ROTOR_ORIGIN, pos, rot)
        add_box(f"blade_{i}", BLADE_SIZE, loc, rotation, mat_blade)


def export_glb(path):
    bpy.ops.object.select_all(action="SELECT")
    bpy.ops.export_scene.gltf(
        filepath=path,
        export_format="GLB",
        use_selection=True,
        export_yup=True,
        export_apply=True,
    )


def main():
    argv = sys.argv
    argv = argv[argv.index("--") + 1:] if "--" in argv else []
    out_path = argv[0] if argv else os.path.join(
        os.path.dirname(os.path.abspath(__file__)),
        "..", "models", "wind_turbine80m_static", "wind_turbine80m_static.glb",
    )
    out_path = os.path.abspath(out_path)

    clear_scene()
    build_turbine()
    export_glb(out_path)
    print(f"Exported: {out_path}")


if __name__ == "__main__":
    main()
