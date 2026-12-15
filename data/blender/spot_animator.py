bl_info = {
    "name": "Spot Animator",
    "author": "Spot",
    "version": (1, 0, 0),
    "blender": (4, 4, 0),
    "location": "View3D > Sidebar > Spot",
    "category": "Animation",
}

import json
import os

import bpy
from bpy.props import BoolProperty, EnumProperty, PointerProperty, StringProperty
from bpy_extras import anim_utils
from bpy_extras.io_utils import ExportHelper, ImportHelper

LEGS = ["fl", "fr", "hl", "hr"]
PARTS = ["hx", "hy", "kn"]
JOINTS = [f"{leg}.{part}" for leg in LEGS for part in PARTS]
AXIS = {"hx": 0, "hy": 1, "kn": 1}
FPS = 50
TO_EASE = {"CONSTANT": "step", "LINEAR": "linear"}
FROM_EASE = {"step": "CONSTANT", "linear": "LINEAR", "smooth": "SINE"}
LEG_NAMES = {"fl": "Avant gauche", "fr": "Avant droite", "hl": "Arrière gauche", "hr": "Arrière droite"}


def standPose():
    pose = {}
    for leg in LEGS:
        pose[f"{leg}.hx"] = 0.1 if leg[1] == "l" else -0.1
        pose[f"{leg}.hy"] = 0.9 if leg[0] == "f" else 1.1
        pose[f"{leg}.kn"] = -1.5
    return pose


def axisOf(name):
    return AXIS[name.split(".")[1]]


def joint(name):
    return bpy.data.objects.get(name)


def getValue(name):
    return joint(name).rotation_euler[axisOf(name)]


def setValue(name, value):
    joint(name).rotation_euler[axisOf(name)] = value


def fcurveOf(name):
    obj = joint(name)
    ad = obj.animation_data
    if not ad or not ad.action:
        return None
    bag = anim_utils.action_get_channelbag_for_slot(ad.action, ad.action_slot)
    if bag is None:
        return None
    return bag.fcurves.find("rotation_euler", index=axisOf(name))


def keyJoint(name, frame):
    joint(name).keyframe_insert("rotation_euler", index=axisOf(name), frame=frame)


def clearAnimation():
    for name in JOINTS:
        obj = joint(name)
        if obj.animation_data:
            obj.animation_data_clear()
    bpy.context.scene.timeline_markers.clear()


def setInterpolation(name, frame, ease):
    fc = fcurveOf(name)
    if fc is None:
        return
    for kp in fc.keyframe_points:
        if abs(kp.co.x - frame) < 1e-4:
            kp.interpolation = FROM_EASE.get(ease, "LINEAR")
            if kp.interpolation == "SINE":
                kp.easing = "EASE_IN_OUT"


def keyFrames():
    frames = set()
    for name in JOINTS:
        fc = fcurveOf(name)
        if fc:
            frames.update(round(kp.co.x, 4) for kp in fc.keyframe_points)
    return sorted(frames)


def easeAt(frame):
    for name in JOINTS:
        fc = fcurveOf(name)
        if fc is None:
            continue
        for kp in fc.keyframe_points:
            if abs(kp.co.x - frame) < 1e-4:
                return TO_EASE.get(kp.interpolation, "smooth")
    return "smooth"


def labelAt(frame):
    for marker in bpy.context.scene.timeline_markers:
        if abs(marker.frame - frame) <= 0.5:
            return marker.name
    return ""


def valueAt(name, frame):
    fc = fcurveOf(name)
    return fc.evaluate(frame) if fc else getValue(name)


def animationsDir():
    path = bpy.path.abspath("//../animation/joints")
    return path if bpy.data.filepath and os.path.isdir(path) else ""


class SpotSettings(bpy.types.PropertyGroup):
    name: StringProperty(name="Nom", default="Spot · nouvelle animation")
    gait: StringProperty(name="Gait", default="custom")
    loop: BoolProperty(name="Boucle", default=False)
    filename: StringProperty(name="Fichier", default="nouvelle.json")


class SPOT_OT_new(bpy.types.Operator):
    bl_idname = "spot.new"
    bl_label = "Nouvelle animation"
    bl_description = "Efface l'animation et pose Spot debout à l'image 0"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        clearAnimation()
        scene = context.scene
        scene.render.fps = FPS
        scene.frame_start = 0
        scene.frame_end = 2 * FPS
        scene.frame_set(0)
        for name, value in standPose().items():
            setValue(name, value)
            keyJoint(name, 0)
            setInterpolation(name, 0, "smooth")
        scene.timeline_markers.new("Debout", frame=0)
        return {"FINISHED"}


class SPOT_OT_stand(bpy.types.Operator):
    bl_idname = "spot.stand"
    bl_label = "Pose debout"
    bl_description = "Met Spot dans la pose debout (sans créer de clé)"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        for name, value in standPose().items():
            setValue(name, value)
        return {"FINISHED"}


class SPOT_OT_key(bpy.types.Operator):
    bl_idname = "spot.key"
    bl_label = "Clé sur les 12 articulations"
    bl_description = "Enregistre la pose actuelle à l'image courante"
    bl_options = {"REGISTER", "UNDO"}

    ease: EnumProperty(name="Transition", items=[("smooth", "Douce", ""), ("linear", "Linéaire", ""),
                                                 ("step", "Saut", "")], default="smooth")

    def execute(self, context):
        frame = context.scene.frame_current
        for name in JOINTS:
            keyJoint(name, frame)
            setInterpolation(name, frame, self.ease)
        return {"FINISHED"}


class SPOT_OT_mirror(bpy.types.Operator):
    bl_idname = "spot.mirror"
    bl_label = "Symétrie"
    bl_description = "Copie la pose d'un côté sur l'autre"
    bl_options = {"REGISTER", "UNDO"}

    direction: EnumProperty(name="Sens", items=[("LR", "Gauche → droite", ""), ("RL", "Droite → gauche", ""),
                                                ("FH", "Avant → arrière", ""), ("HF", "Arrière → avant", "")])

    def execute(self, context):
        pairs = {"LR": [("fl", "fr"), ("hl", "hr")], "RL": [("fr", "fl"), ("hr", "hl")],
                 "FH": [("fl", "hl"), ("fr", "hr")], "HF": [("hl", "fl"), ("hr", "fr")]}[self.direction]
        sideways = self.direction in ("LR", "RL")
        for src, dst in pairs:
            for part in PARTS:
                value = getValue(f"{src}.{part}")
                setValue(f"{dst}.{part}", -value if sideways and part == "hx" else value)
        return {"FINISHED"}


class SPOT_OT_import(bpy.types.Operator, ImportHelper):
    bl_idname = "spot.import_json"
    bl_label = "Importer JSON"
    bl_description = "Charge une animation data/animation/joints/*.json"
    bl_options = {"REGISTER", "UNDO"}

    filename_ext = ".json"
    filter_glob: StringProperty(default="*.json", options={"HIDDEN"})

    def invoke(self, context, event):
        if animationsDir():
            self.filepath = animationsDir() + os.sep
        return super().invoke(context, event)

    def execute(self, context):
        with open(self.filepath, "r", encoding="UTF-8") as file:
            data = json.load(file)
        if data.get("format") != "urdfbase.sequence":
            self.report({"ERROR"}, "Format non reconnu (attendu : urdfbase.sequence)")
            return {"CANCELLED"}
        load(context, data)
        settings = context.scene.spot
        settings.filename = os.path.basename(self.filepath)
        return {"FINISHED"}


def load(context, data):
    clearAnimation()
    scene = context.scene
    settings = scene.spot
    settings.name = data.get("name", "")
    settings.gait = data.get("source", {}).get("gait", "custom")
    settings.loop = bool(data.get("loop", False))
    frames = data["frames"]
    duration = float(data["duration"])
    scene.render.fps = FPS
    scene.frame_start = 0
    scene.frame_end = max(1, round(duration * FPS))
    stand = standPose()
    count = len(frames)
    for i, frame in enumerate(frames):
        f = frame["t"] * FPS
        if i + 1 < count:
            ease = frames[i + 1].get("ease", "linear")
        else:
            ease = frames[0].get("ease", "linear") if settings.loop else "linear"
        for name in JOINTS:
            setValue(name, frame["joints"].get(name, stand[name]))
            keyJoint(name, f)
            setInterpolation(name, f, ease)
        if frame.get("label"):
            scene.timeline_markers.new(frame["label"], frame=round(f))
    if settings.loop and frames and frames[-1]["t"] < duration - 1e-6:
        for name in JOINTS:
            setValue(name, frames[0]["joints"].get(name, stand[name]))
            keyJoint(name, duration * FPS)
    scene.frame_set(0)


class SPOT_OT_export(bpy.types.Operator, ExportHelper):
    bl_idname = "spot.export_json"
    bl_label = "Exporter JSON"
    bl_description = "Écrit l'animation au format urdfbase.sequence"

    filename_ext = ".json"
    filter_glob: StringProperty(default="*.json", options={"HIDDEN"})

    def invoke(self, context, event):
        self.filepath = os.path.join(animationsDir(), context.scene.spot.filename)
        return super().invoke(context, event)

    def execute(self, context):
        data = dump(context)
        if not data["frames"]:
            self.report({"ERROR"}, "Aucune clé d'animation")
            return {"CANCELLED"}
        with open(self.filepath, "w", encoding="UTF-8") as file:
            json.dump(data, file, indent=2, ensure_ascii=False)
        context.scene.spot.filename = os.path.basename(self.filepath)
        self.report({"INFO"}, f"{len(data['frames'])} clés → {self.filepath}")
        return {"FINISHED"}


def dump(context):
    scene = context.scene
    settings = scene.spot
    fps = scene.render.fps / scene.render.fps_base
    start = scene.frame_start
    duration = (scene.frame_end - start) / fps
    times = [f for f in keyFrames() if start - 1e-4 <= f <= scene.frame_end + 1e-4]
    frames = []
    for i, f in enumerate(times):
        if i > 0:
            ease = easeAt(times[i - 1])
        else:
            ease = easeAt(times[-1]) if settings.loop else "smooth"
        frames.append({
            "t": round((f - start) / fps, 4),
            "label": labelAt(f),
            "ease": ease,
            "joints": {name: round(valueAt(name, f), 4) for name in JOINTS},
        })
    return {
        "format": "urdfbase.sequence",
        "version": 2,
        "name": settings.name,
        "model": "Boston Dynamics Spot",
        "loop": settings.loop,
        "source": {"gait": settings.gait},
        "duration": round(duration, 4),
        "frames": frames,
    }


class SPOT_PT_panel(bpy.types.Panel):
    bl_space_type = "VIEW_3D"
    bl_region_type = "UI"
    bl_category = "Spot"
    bl_label = "Animation Spot"

    def draw(self, context):
        layout = self.layout
        scene = context.scene
        settings = scene.spot
        col = layout.column(align=True)
        col.prop(settings, "name")
        col.prop(settings, "gait")
        col.prop(settings, "filename")
        row = layout.row(align=True)
        row.prop(settings, "loop")
        fps = scene.render.fps / scene.render.fps_base
        row.label(text=f"Durée : {(scene.frame_end - scene.frame_start) / fps:.2f} s")
        row = layout.row(align=True)
        row.operator("spot.import_json", icon="IMPORT")
        row.operator("spot.export_json", icon="EXPORT")
        layout.operator("spot.new", icon="FILE_NEW")
        layout.separator()
        row = layout.row(align=True)
        row.operator("spot.stand", icon="ARMATURE_DATA")
        row.operator_menu_enum("spot.mirror", "direction", icon="MOD_MIRROR")
        row = layout.row(align=True)
        for ease, label in (("smooth", "Clé douce"), ("linear", "Clé linéaire"), ("step", "Clé saut")):
            row.operator("spot.key", text=label, icon="KEY_HLT").ease = ease
        for leg in LEGS:
            box = layout.box()
            box.label(text=LEG_NAMES[leg])
            col = box.column(align=True)
            for part in PARTS:
                obj = joint(f"{leg}.{part}")
                if obj:
                    col.prop(obj, "rotation_euler", index=AXIS[part], text=part)


CLASSES = [SpotSettings, SPOT_OT_new, SPOT_OT_stand, SPOT_OT_key, SPOT_OT_mirror, SPOT_OT_import,
           SPOT_OT_export, SPOT_PT_panel]


def register():
    for cls in CLASSES:
        old = getattr(bpy.types, cls.__name__, None)
        if old is not None:
            bpy.utils.unregister_class(old)
    for cls in CLASSES:
        bpy.utils.register_class(cls)
    bpy.types.Scene.spot = PointerProperty(type=SpotSettings)


def unregister():
    del bpy.types.Scene.spot
    for cls in reversed(CLASSES):
        bpy.utils.unregister_class(cls)


if __name__ == "__main__":
    register()
