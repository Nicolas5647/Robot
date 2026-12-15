import os
from collections import namedtuple

import Sofa.Core
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as R, Slerp
from splib3 import animation
from urchin import URDF

from modules.common.paths import DATA
from modules.spot.animation import (LEGS, LinearRamp, feetAt, findKeyframes, hasRootFrames,
                                    keyframeTimes, loadAnimations)

URDF_PATH = os.path.join(DATA, "model.urdf")
IDENTITY = (0, 0, 0, 0, 0, 0, 1)
LEG_JOINTS = (".hx", ".hy", ".kn")
FOOT = np.array([0.0, 0.0, -0.35])
GOALS = [[0.594152228928174, 0.1659450060830276, -0.5408313014780995],
         [0.5941522289614842, -0.1659449980128254, -0.540831302760199],
         [-0.0015037042913236265, 0.1659449964009789, -0.5335857022040742],
         [-0.0015037043397926886, -0.1659450018970651, -0.5335857006252905]]

STEP_ORDER = [3, 1, 2, 0]
STEP_DURATION = 0.6
STEP_HEIGHT = 0.08
STEP_SHIFT = 0.5
STEP_THRESHOLD = 0.02

Phase = namedtuple("Phase", ["duration", "body", "feet", "leg"])


def setupInverse(rootnode, simulation, position=IDENTITY, name="SpotRobot", fixed=False):
    spot = simulation.getChild(name)
    robot = spot.Robot
    addJointActuator(robot)
    if fixed:
        fixRootJoint(spot.RootJoint)
    else:
        addSlidingActuator(spot.RootJoint)
    target = addTarget(rootnode, position)
    goals = addGoals(target)
    addEffector(robot, goals)
    if not fixed:
        addRootJointEffector(robot.Joints.root_joint, target.MechanicalObject)
    return target, goals


def jointsAt(anim, dt, factor):
    i, j, local = findKeyframes(dt, factor)
    return LinearRamp(anim["frames"][i]["q"], anim["frames"][j]["q"], local)


def spotAnimation(goals, anim, dt, factor, posture=None):
    goals.mapping.initialPoints = feetAt(anim, dt, factor).tolist()
    if posture is not None and "q" in anim["frames"][0]:
        posture.rest_position = [[v] for v in jointsAt(anim, dt, factor)]


def toWorld(pose, local):
    return R.from_quat(pose[3:]).apply(local) + pose[:3]


def toLocal(pose, world):
    return R.from_quat(pose[3:]).inv().apply(world - pose[:3])


def blendPose(a, b, s):
    position = LinearRamp(a[:3], b[:3], s)
    rotation = Slerp([0, 1], R.from_quat([a[3:], b[3:]]))(s).as_quat()
    return np.concatenate([position, rotation])


def standingPose(world, anim, z):
    frame = anim["frames"][0]
    tilt = R.identity()
    if "root" in frame:
        _, pitch, roll = R.from_quat(frame["root"][3:]).as_euler("ZYX")
        tilt = R.from_euler("YX", [pitch, roll])
        z = frame["root"][2]
    feet = world[:, :2]
    local = tilt.apply(np.array([frame[leg] for leg in LEGS], dtype=float))[:, :2]
    worldAxis = feet[:2].mean(axis=0) - feet[2:].mean(axis=0)
    localAxis = local[:2].mean(axis=0) - local[2:].mean(axis=0)
    heading = R.from_euler("z", np.arctan2(worldAxis[1], worldAxis[0]) - np.arctan2(localAxis[1], localAxis[0]))
    center = feet.mean(axis=0) - heading.apply(np.append(local.mean(axis=0), 0))[:2]
    return np.concatenate([[center[0], center[1], z], (heading * tilt).as_quat()])


def planSteps(begin, start, anim, z, fixed):
    end = begin if fixed else standingPose(start, anim, z)
    final = toWorld(end, np.array([anim["frames"][0][leg] for leg in LEGS], dtype=float))
    phases = [Phase(0.0, begin, start, None)]
    if not fixed:
        moving = [i for i in STEP_ORDER if np.linalg.norm(final[i, :2] - start[i, :2]) > STEP_THRESHOLD]
        feet = start
        for count, leg in enumerate(moving):
            others = np.arange(len(LEGS)) != leg
            shifted = blendPose(begin, end, (count + 1) / (len(moving) + 1))
            shifted[:2] += STEP_SHIFT * (feet[others, :2].mean(axis=0) - feet[:, :2].mean(axis=0))
            stepped = feet.copy()
            stepped[leg] = final[leg]
            phases += [Phase(STEP_DURATION, shifted, feet, None), Phase(STEP_DURATION, shifted, stepped, leg)]
            feet = stepped
    phases.append(Phase(STEP_DURATION if len(phases) > 1 else 1.0, end, final, None))
    return phases


class LegKinematics:

    def __init__(self, urdf=URDF_PATH):
        model = URDF.load(urdf)
        self.chains = {}
        for leg in LEGS:
            joints = [model.joint_map[leg + suffix] for suffix in LEG_JOINTS]
            self.chains[leg] = ([j.origin[:3, 3] for j in joints], [np.asarray(j.axis, dtype=float) for j in joints],
                                [j.limit.lower for j in joints], [j.limit.upper for j in joints])

    def foot(self, leg, q):
        origins, axes, _, _ = self.chains[leg]
        p = FOOT
        for origin, axis, angle in zip(origins[::-1], axes[::-1], q[::-1]):
            p = origin + R.from_rotvec(axis * angle).apply(p)
        return p

    def solve(self, leg, target, guess):
        _, _, lower, upper = self.chains[leg]
        return least_squares(lambda q: self.foot(leg, q) - target, np.clip(guess, lower, upper),
                             bounds=(lower, upper), xtol=1e-8, ftol=1e-8).x


class PostureSolver:

    def __init__(self, posture):
        self.posture = posture
        self.kinematics = LegKinematics()
        names = [n.name.value for n in jointNodes(posture.getContext())]
        self.indices = {leg: [names.index(leg + suffix) for suffix in LEG_JOINTS] for leg in LEGS}

    def current(self):
        return np.array(self.posture.rest_position.value, dtype=float).ravel()

    def apply(self, local, guess):
        rest = np.array(guess, dtype=float)
        for i, leg in enumerate(LEGS):
            indices = self.indices[leg]
            rest[indices] = self.kinematics.solve(leg, local[i], rest[indices])
        self.posture.rest_position = [[v] for v in rest]


class StepTransition:

    def __init__(self, target, goals, anim, z, fixed=False, solver=None):
        self.target = target
        self.goals = goals
        begin = np.array(target.MechanicalObject.position.value[0], dtype=float)
        start = toWorld(begin, np.array(goals.mapping.initialPoints.value, dtype=float))
        self.phases = planSteps(begin, start, anim, z, fixed)
        self.ends = np.cumsum([phase.duration for phase in self.phases])
        self.duration = float(self.ends[-1])
        self.solver = solver if "q" in anim["frames"][0] else None
        if self.solver is not None:
            self.postures = (self.solver.current(), np.asarray(anim["frames"][0]["q"], dtype=float))

    def update(self, factor):
        time = factor * self.duration
        index = min(max(int(np.searchsorted(self.ends, time)), 1), len(self.phases) - 1)
        previous, phase = self.phases[index - 1], self.phases[index]
        s = min(max((time - self.ends[index - 1]) / phase.duration, 0.0), 1.0)
        s = s * s * (3 - 2 * s)
        body = blendPose(previous.body, phase.body, s)
        feet = LinearRamp(previous.feet, phase.feet, s)
        if phase.leg is not None:
            feet[phase.leg, 2] += STEP_HEIGHT * np.sin(np.pi * s)
        with self.target.MechanicalObject.position.writeableArray() as w:
            w[0] = body
        local = toLocal(body, feet)
        self.goals.mapping.initialPoints = local.tolist()
        if self.solver is not None:
            self.solver.apply(local, LinearRamp(*self.postures, factor))


def composePose(begin, relPosition, relRotation):
    rotation = R.from_quat(begin[3:])
    return np.concatenate([begin[:3] + rotation.apply(relPosition), (rotation * relRotation).as_quat()])


def targetAnimation(target, frames, dt, state, factor):
    mo = target.MechanicalObject
    if state["begin"] is None or (state["previous"] is not None and factor < state["previous"]):
        state["begin"] = np.array(mo.position.value[0], dtype=float)
    state["previous"] = factor

    if len(frames) == 1:
        move = np.asarray(frames[0], dtype=float)
        relPosition = move[:3] * factor
        relRotation = Slerp([0, 1], R.from_quat([IDENTITY[3:], move[3:]]))(factor)
    else:
        i, j, local = findKeyframes(dt, factor)
        if j < i:
            j, local = i, 0.0
        a, b = np.asarray(frames[i], dtype=float), np.asarray(frames[j], dtype=float)
        relPosition = LinearRamp(a[:3], b[:3], local)
        relRotation = Slerp([0, 1], R.from_quat([a[3:], b[3:]]))(local)

    with mo.position.writeableArray() as w:
        w[0] = composePose(state["begin"], relPosition, relRotation)


def relativeRootFrames(anim):
    roots = np.array([f["root"] for f in anim["frames"]], dtype=float)
    rotation0 = R.from_quat(roots[0, 3:])
    relPositions = rotation0.inv().apply(roots[:, :3] - roots[0, :3])
    relRotations = (rotation0.inv() * R.from_quat(roots[:, 3:])).as_quat()
    return np.hstack([relPositions, relRotations]).tolist()


def targetFrames(anim):
    if len(anim["frames"]) <= 1:
        return [list(IDENTITY)]
    if hasRootFrames(anim):
        return relativeRootFrames(anim)
    stride = float(np.ptp([f["fl"][0] for f in anim["frames"]]))
    return [[stride, 0, 0, 0, 0, 0, 1]]


class AnimationController(Sofa.Core.Controller):

    def __init__(self, target, goals, manager, fixed=False, folder=None, posture=None, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.name = "AnimationController"
        self.target = target
        self.goals = goals
        self.manager = manager
        self.fixed = fixed
        self.solver = PostureSolver(posture) if posture is not None else None
        self.standZ = float(target.MechanicalObject.position.value[0][2])
        self.animations = loadAnimations(folder) if folder else loadAnimations()
        self.targetFrames = {key: targetFrames(anim) for key, anim in self.animations.items()}
        self.index = 0
        self.started = False
        self.switching = False
        self.running = []

    def startAnimations(self, key):
        anim = self.animations[key]
        dt = keyframeTimes(anim)
        posture = self.solver.posture if self.solver else None
        animation.animate(spotAnimation, {"goals": self.goals, "anim": anim, "dt": dt, "posture": posture},
                          duration=anim["duration"], mode="loop")
        self.running.append(self.manager.animations[-1])
        if not self.fixed:
            state = {"begin": None, "previous": None}
            animation.animate(targetAnimation, {"target": self.target, "frames": self.targetFrames[key], "dt": dt,
                                                "state": state},
                              duration=anim["duration"], mode="loop")
            self.running.append(self.manager.animations[-1])
        self.switching = False

    def stopAnimations(self):
        for current in self.running:
            self.manager.removeAnimation(current)
        self.running = []

    def syncGoals(self):
        if self.solver is None:
            return
        joints = self.solver.posture.getContext().Joints
        pose = np.array(self.target.MechanicalObject.position.value[0], dtype=float)
        feet = np.array([joints.getChild(leg + ".kn").Effector.MechanicalObject.position.value[0] for leg in LEGS],
                        dtype=float)
        self.goals.mapping.initialPoints = toLocal(pose, feet).tolist()

    def next(self):
        if self.switching:
            return
        key = list(self.animations)[self.index]
        self.index = (self.index + 1) % len(self.animations)
        print(f"{key} animation")
        self.switching = True
        self.stopAnimations()
        step = StepTransition(self.target, self.goals, self.animations[key], self.standZ, self.fixed, self.solver)
        animation.animate(step.update, {}, duration=step.duration, onDone=lambda factor: self.startAnimations(key))

    def onKeypressedEvent(self, event):
        self.next()

    def onAnimateBeginEvent(self, event):
        if self.started:
            return
        self.started = True
        self.syncGoals()
        self.next()


def jointNodes(robot):
    return [n for n in robot.Joints.children if n.name.value not in ("universe", "root_joint")]


def addJointActuator(robot, maxAngleVariation=0.015):
    urdf = URDF.load(URDF_PATH)
    q0 = np.array(robot.dofs.position.value, dtype=float).ravel()
    for i, node in enumerate(jointNodes(robot)):
        limit = urdf.joint_map[node.name.value].limit
        offset = q0[i] / 2
        robot.addObject("JointActuator", template="Vec1", name=f"joint{i}", index=i,
                        initAngle=offset, minAngle=limit.lower - offset, maxAngle=limit.upper - offset,
                        maxAngleVariation=maxAngleVariation, minEffort=-limit.effort, maxEffort=limit.effort)


def fixRootJoint(node):
    node.addObject("UniformMass", template="Rigid3", totalMass=16)
    node.addObject("FixedProjectiveConstraint", template="Rigid3", indices=0)


def addSlidingActuator(node):
    node.addObject("UniformMass", template="Rigid3", totalMass=16)
    for axis, name in enumerate(["SlideX", "SlideY", "SlideZ", "RotateX", "RotateY", "RotateZ"]):
        direction = [0] * 6
        direction[axis] = 1
        force = 10000 if axis < 3 else 1000
        node.addObject("SlidingActuator", name=name, template="Rigid3", indices=0, direction=direction,
                       maxDispVariation=0.1, maxForce=force, minForce=-force)


def addEffector(robot, goals, weight=1):
    for leg in LEGS:
        effector = robot.Joints.getChild(leg + ".kn").addChild("Effector")
        effector.addObject("MechanicalObject", name="MechanicalObject", position=FOOT.tolist())
        effector.addObject("PositionEffector", indices=0, effectorGoal=goals.getChild(leg).dofs.position.getLinkPath(),
                           weight=weight, useDirections=[1, 1, 1])
        effector.addObject("RigidMapping")


def addRootJointEffector(node, target, weight=5):
    effector = node.addChild("Effector")
    effector.addObject("MechanicalObject", template="Rigid3", position=list(IDENTITY),
                       showObject=True, drawMode=2, showObjectScale=0.1)
    effector.addObject("PositionEffector", template="Rigid3", indices=0, effectorGoal=target.position.getLinkPath(),
                       weight=weight, useDirections=[1, 1, 1, 1, 1, 1])
    effector.addObject("RigidMapping")


def addGoals(target):
    goals = target.addChild("Goals")
    goals.addObject("MechanicalObject", name="dofs", template="Vec3", position=GOALS,
                    showObject=True, showObjectScale=0.05, drawMode=2)
    goals.addObject("RigidMapping", name="mapping")
    for i, leg in enumerate(LEGS):
        goal = goals.addChild(leg)
        goal.addObject("MechanicalObject", name="dofs", template="Vec3")
        goal.addObject("SubsetMapping", input=goals.dofs.getLinkPath(), output=goal.dofs.getLinkPath(),
                       indices=[i], handleTopologyChange=False)
    return goals


def addTarget(rootnode, position=IDENTITY):
    target = rootnode.addChild("Target")
    target.addObject("MechanicalObject", template="Rigid3", position=list(position), showObject=True,
                     showObjectScale=0.15)
    return target
