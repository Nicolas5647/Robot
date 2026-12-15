import os
import sys
import xml.etree.ElementTree as ET

import bpy
from mathutils import Vector

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
DATA = os.path.join(REPO, "data")
URDF = os.path.join(DATA, "model.urdf")
ADDON = os.path.join(HERE, "spot_animator.py")
OUTPUT = sys.argv[sys.argv.index("--") + 1] if "--" in sys.argv else os.path.join(DATA, "blender", "spot_animator.blend")
FOOT = (0.0, 0.0, -0.35)


def floats(text, default):
    return [float(v) for v in text.split()] if text else list(default)


def readUrdf():
    root = ET.parse(URDF).getroot()
    links = {}
    for link in root.findall("link"):
        visual = link.find("visual")
        if visual is None:
            continue
        mesh = visual.find("geometry/mesh")
        color = visual.find("material/color")
        origin = visual.find("origin")
        links[link.get("name")] = {
            "mesh": os.path.join(DATA, mesh.get("filename")),
            "color": floats(color.get("rgba") if color is not None else None, (0.6, 0.6, 0.6, 1)),
            "xyz": floats(origin.get("xyz") if origin is not None else None, (0, 0, 0)),
            "rpy": floats(origin.get("rpy") if origin is not None else None, (0, 0, 0)),
        }
    joints = []
    for j in root.findall("joint"):
        origin = j.find("origin")
        limit = j.find("limit")
        joints.append({
            "name": j.get("name"),
            "parent": j.find("parent").get("link"),
            "child": j.find("child").get("link"),
            "xyz": floats(origin.get("xyz") if origin is not None else None, (0, 0, 0)),
            "rpy": floats(origin.get("rpy") if origin is not None else None, (0, 0, 0)),
            "axis": floats(j.find("axis").get("xyz"), (1, 0, 0)).index(1.0),
            "limit": (float(limit.get("lower")), float(limit.get("upper"))),
        })
    return links, joints


def resetScene():
    bpy.ops.wm.read_factory_settings(use_empty=True)


def material(name, rgba):
    mat = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    mat.diffuse_color = rgba
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    if bsdf:
        bsdf.inputs["Base Color"].default_value = rgba
        bsdf.inputs["Roughness"].default_value = 0.5
    return mat


def empty(name, parent, location=(0, 0, 0), rotation=(0, 0, 0), display="ARROWS", size=0.05):
    obj = bpy.data.objects.new(name, None)
    obj.empty_display_type = display
    obj.empty_display_size = size
    bpy.context.scene.collection.objects.link(obj)
    obj.parent = parent
    obj.location = location
    obj.rotation_mode = "XYZ"
    obj.rotation_euler = rotation
    return obj


def visual(linkName, info, parent):
    bpy.ops.wm.stl_import(filepath=info["mesh"])
    obj = bpy.context.selected_objects[0]
    obj.name = linkName + ".mesh"
    obj.parent = parent
    obj.location = info["xyz"]
    obj.rotation_euler = info["rpy"]
    obj.hide_select = True
    obj.data.materials.clear()
    obj.data.materials.append(material(linkName, info["color"]))
    for poly in obj.data.polygons:
        poly.use_smooth = False
    return obj


def lockedJoint(obj, axis, limit):
    obj.lock_location = (True, True, True)
    obj.lock_rotation = tuple(i != axis for i in range(3))
    con = obj.constraints.new("LIMIT_ROTATION")
    con.owner_space = "LOCAL"
    con.use_transform_limit = True
    setattr(con, "use_limit_" + "xyz"[axis], True)
    setattr(con, "min_" + "xyz"[axis], limit[0])
    setattr(con, "max_" + "xyz"[axis], limit[1])
    obj.empty_display_type = "CIRCLE"
    obj.empty_display_size = 0.07 if axis == 0 else 0.06
    obj.show_in_front = True
    if axis == 0:
        obj.empty_display_type = "SINGLE_ARROW"
        obj.empty_display_size = 0.12


def build():
    resetScene()
    links, joints = readUrdf()
    scene = bpy.context.scene
    scene.unit_settings.system = "METRIC"
    base = empty("base", None, display="CUBE", size=0.04)
    base.lock_rotation = (True, True, True)
    frames = {"base": base}
    visual("base", links["base"], base)
    pending = list(joints)
    while pending:
        for j in list(pending):
            if j["parent"] not in frames:
                continue
            obj = empty(j["name"], frames[j["parent"]], j["xyz"], j["rpy"])
            lockedJoint(obj, j["axis"], j["limit"])
            frames[j["child"]] = obj
            if j["child"] in links:
                visual(j["child"], links[j["child"]], obj)
            pending.remove(j)
    for leg in ("fl", "fr", "hl", "hr"):
        foot = empty(leg + ".foot", frames[leg + ".lleg"], FOOT, display="SPHERE", size=0.02)
        foot.hide_select = True
    return base


def addonText():
    text = bpy.data.texts.new("spot_animator.py")
    with open(ADDON, "r", encoding="UTF-8") as file:
        text.write(file.read())
    text.use_module = True
    exec(compile(text.as_string(), ADDON, "exec"), {"__name__": "__main__"})


def groundAndLights(base):
    scene = bpy.context.scene
    scene.frame_set(0)
    bpy.context.view_layer.update()
    low = min((obj.matrix_world @ Vector(c)).z for obj in scene.objects if obj.type == "MESH"
              for c in obj.bound_box)
    base.location.z = -low
    bpy.ops.mesh.primitive_plane_add(size=6, location=(0, 0, 0))
    floor = bpy.context.active_object
    floor.name = "sol"
    floor.hide_select = True
    floor.data.materials.append(material("sol", (0.8, 0.8, 0.8, 1)))
    sun = bpy.data.objects.new("soleil", bpy.data.lights.new("soleil", "SUN"))
    sun.data.energy = 3
    sun.rotation_euler = (0.7, 0.2, 0.8)
    scene.collection.objects.link(sun)
    cam = bpy.data.objects.new("camera", bpy.data.cameras.new("camera"))
    scene.collection.objects.link(cam)
    cam.location = (1.6, -1.9, 1.0)
    target = Vector((0, 0, base.location.z * 0.6))
    cam.rotation_euler = (target - cam.location).to_track_quat("-Z", "Y").to_euler()
    scene.camera = cam
    world = bpy.data.worlds.new("monde")
    world.color = (0.18, 0.2, 0.23)
    scene.world = world


def main():
    base = build()
    addonText()
    bpy.ops.spot.new()
    groundAndLights(base)
    scene = bpy.context.scene
    scene.render.engine = "BLENDER_EEVEE"
    scene.render.resolution_x, scene.render.resolution_y = 1280, 720
    os.makedirs(os.path.dirname(OUTPUT), exist_ok=True)
    bpy.ops.wm.save_as_mainfile(filepath=OUTPUT, relative_remap=True)
    print("Scène enregistrée :", OUTPUT)


main()
