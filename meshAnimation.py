import json
import os
import sys

import Sofa
import Sofa.Core
import numpy as np
from scipy.spatial.transform import Rotation as R

from modules.common.header import addHeader, addSolvers
from modules.common.paths import DATA
from modules.spot.animation import LEGS, LinearRamp, findKeyframes
from modules.spot.collision import addFloor, addFootCollision
from modules.spot.spot import setupRobot
from modules.spot.robotconfigurations import spot_ctrl_joint_infos

ANIMATION = "animation/joints/bow_stretch.json"
DT = 0.05
JOINTS = {leg: [leg + ".hx", leg + ".hy", leg + ".kn"] for leg in LEGS}
NAMES = [n for leg in LEGS for n in JOINTS[leg]]
REST = {n: spot_ctrl_joint_infos[n].pos_desired if n in spot_ctrl_joint_infos else 0.0 for n in NAMES}

STANDING = [0, 0, -0.02, 0, 0, 0, 1]
SETTLE = 1.5

def ease(kind, s):
    return s * s * (3 - 2 * s) if kind == "smooth" else s


def read(path=ANIMATION):
    with open(path, "r", encoding="UTF-8") as file:
        js = json.load(file)
    if js.get("format") == "urdfbase.sequence":
        data = js
    else:
        frameDuration = js["FrameDuration"]
        frames = np.array(js["Frames"])
        nameJoints = ["fr.hx", "fr.hy", "fr.kn", "fl.hx", "fl.hy", "fl.kn",
                      "hr.hx", "hr.hy", "hr.kn", "hl.hx", "hl.hy", "hl.kn"]
        data = {"duration": len(frames) * frameDuration, "frames": []}
        for i in range(len(frames)):
            data["frames"].append({"t": i * frameDuration,
                                   "joints": {nameJoints[j]: frames[i, 7 + j] for j in range(len(nameJoints))}})
    dt = [value["t"] / data["duration"] if data["duration"] != 0 else value["t"] for value in data["frames"]]
    return data, dt


def animationPath():
    name = sys.argv[1] if len(sys.argv) > 1 else ANIMATION
    for path in (name, os.path.join(DATA, name)):
        if os.path.isfile(path):
            return os.path.abspath(path)
    raise FileNotFoundError(f"animation introuvable : {name} (ni tel quel, ni dans {DATA})")


def createScene(rootnode):
    settings, modelling, simulation = addHeader(rootnode, inverse=False, withCollision=True, friction=0.8)
    rootnode.LocalMinDistance.alarmDistance = 0.2
    rootnode.LocalMinDistance.contactDistance = 0.01
    rootnode.LocalMinDistance.angleCone = 0.01

    addSolvers(simulation, rayleighMass=1, rayleighStiffness=0.01)
    rootnode.VisualStyle.displayFlags = ["showVisual", "showDetectionOutputs", "showCollisionModels"]
    rootnode.addObject("InteractiveCamera", name="camera")
    rootnode.addObject("PointCloudRenderer", name="renderer", camera=rootnode.camera.linkpath)

    robot, _ = setupRobot(rootnode, simulation, position=STANDING, withConstraint=True,
                           withCloud=False, withCollision=True)
    addFootCollision(robot.Joints)
    feet = addFeet(robot)
    root = simulation.SpotRobot.RootJoint.getObject("Free-Flyer")
    simulation.SpotRobot.RootJoint.addObject('UniformMass', name="mass", totalMass=10)

    path = animationPath()
    output = os.path.join(DATA, "animation/reverse", os.path.basename(path))
    print(f"animation : {path} -> {output}")
    data, dt = read(path)
    constraints = {c.name.value: c for c in robot.objects if c.getClassName() == "JointConstraint"}
    rootnode.addObject(CollisionRecorder(data, dt, constraints, robot.dofs, root, feet, output, name="CollisionRecorder"))
    addFloor(rootnode)


def addFeet(robot):
    feet = {}
    for leg in LEGS:
        foot = robot.Joints.getChild(leg + ".kn").addChild("Foot")
        feet[leg] = foot.addObject("MechanicalObject", name="MechanicalObject", position=[0, 0, -0.35],
                                   showObject=True, showObjectScale=0.1)
        foot.addObject("RigidMapping")
    return feet


def jointsAt(data, dt, factor):
    i, j, local = findKeyframes(dt, factor)
    begin, end = data["frames"][i]["joints"], data["frames"][j]["joints"]
    local = ease(data["frames"][j].get("ease"), local)
    return {n: float(LinearRamp(begin.get(n, REST[n]), end.get(n, REST[n]), local)) for n in NAMES}


class CollisionRecorder(Sofa.Core.Controller):

    def __init__(self, data, dt, constraints, dofs, root, feet, output, *args, **kwargs):
        Sofa.Core.Controller.__init__(self, *args, **kwargs)
        self.output = output
        self.data = data
        self.dt = dt
        self.constraints = constraints
        self.dofs = dofs
        self.root = root
        self.feet = feet
        self.duration = float(data["duration"])
        self.warmup = self.duration if data.get("loop", True) else 0.0
        self.times = np.round(np.arange(0, self.duration + 1e-9, DT), 6)
        self.index = {name: int(c.index.value) for name, c in constraints.items()}
        self.initial = None
        self.first = jointsAt(data, dt, 0.0)
        self.frames = []
        self.done = False

    def setJoints(self, joints):
        for name, value in joints.items():
            if name in self.constraints:
                self.constraints[name].value = value - self.initial[name]

    def onAnimateBeginEvent(self, event):
        if self.done and not self.data.get("loop", True):
            return
        if self.initial is None:
            q = np.ravel(self.dofs.position.value)
            self.initial = {name: float(q[i]) for name, i in self.index.items()}
        t = self.getContext().getRoot().time.value
        if t < SETTLE:
            s = min(t / (0.5 * SETTLE), 1.0)
            self.setJoints({n: LinearRamp(self.initial[n], self.first[n], ease("smooth", s)) for n in NAMES})
            return
        played = t - SETTLE
        factor = (played % self.duration) / self.duration if self.duration > 0 else 1.0
        if played >= self.warmup + self.duration and not self.data.get("loop", True):
            factor = 1.0
        self.setJoints(jointsAt(self.data, self.dt, factor))

    def onAnimateEndEvent(self, event):
        if self.done:
            return
        t = self.getContext().getRoot().time.value - SETTLE - self.warmup
        while len(self.frames) < len(self.times) and t >= self.times[len(self.frames)] - 1e-6:
            self.frames.append(self.entry(float(self.times[len(self.frames)])))
        if len(self.frames) == len(self.times):
            self.done = True
            self.write()

    def entry(self, t):
        pose = np.array(self.root.position.value[0], dtype=float)
        rotation = R.from_quat(pose[3:])
        q = np.ravel(self.dofs.position.value)
        frame = {"t": t}
        for leg in LEGS:
            world = np.array(self.feet[leg].position.value[0], dtype=float)
            frame[leg] = rotation.inv().apply(world - pose[:3]).tolist()
        frame["root"] = pose.tolist()
        frame["q"] = [float(q[self.index[n]]) for n in NAMES]
        return frame

    def write(self):
        with open(self.output, "w", encoding="UTF-8") as f:
            json.dump({"duration": self.duration, "frames": self.frames}, f, indent=2)
        roots = np.array([f["root"] for f in self.frames])
        drift = np.linalg.norm(roots[-1, :2] - roots[0, :2])
        angles = np.degrees(R.from_quat(roots[:, 3:]).as_euler("ZYX"))
        tilt = np.max(np.abs(angles[:, 1:]))
        turn = angles[-1, 0] - angles[0, 0]
        print(f"{len(self.frames)} frames sauvegardées dans {self.output} : deplacement={100 * drift:.1f}cm "
              f"rotation={turn:+.1f}deg hauteur={roots[:, 2].min():.3f}..{roots[:, 2].max():.3f}m "
              f"inclinaison_max={tilt:.1f}deg")
