import os

import Sofa.Core
import numpy as np
from scipy.spatial.transform import Rotation as R, Slerp
from splib3 import animation
from urchin import URDF

from modules.common.paths import DATA
from modules.spot.animation import (LEGS, LinearRamp, feetAt, findKeyframes, hasRootFrames,
                                    keyframeTimes, loadAnimations)

URDF_PATH = os.path.join(DATA, "model.urdf")
IDENTITY = (0, 0, 0, 0, 0, 0, 1)
FOOT = np.array([0.0, 0.0, -0.35])
GOALS = [[0.594152228928174, 0.1659450060830276, -0.5408313014780995],
         [0.5941522289614842, -0.1659449980128254, -0.540831302760199],
         [-0.0015037042913236265, 0.1659449964009789, -0.5335857022040742],
         [-0.0015037043397926886, -0.1659450018970651, -0.5335857006252905]]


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


def spotAnimation(goals, anim, dt, factor):
    goals.mapping.initialPoints = feetAt(anim, dt, factor).tolist()

beginTransi = None
def transition(goals, anim, factor):
    global beginTransi
    if factor == 0:
        beginTransi = np.array(goals.mapping.initialPoints.value, copy=True)
    
    pos = [LinearRamp(beginTransi[i], anim["frames"][0][leg], factor) for i, leg in enumerate(LEGS)]
    goals.mapping.initialPoints = pos

def delayTargetAnimation(goals, anim, dt, controller, factor):
    animation.animate(spotAnimation, {"goals": goals, "anim": anim, "dt": dt},
                        duration=anim["duration"], mode="loop")
    controller.currentSpotAnim = controller.manager.animations[-1]    

def composePose(begin, relPosition, relRotation):
    rotationBegin = R.from_quat(begin[3:])
    position = begin[:3] + rotationBegin.apply(relPosition)
    rotation = (rotationBegin * relRotation).as_quat()
    return position, rotation


def targetAnimation(target, frames, dt, state, factor):
    mo = target.MechanicalObject

    if state["begin"] is None or (state["previous"] is not None and factor < state["previous"]):
        state["begin"] = np.array(mo.position.value[0], dtype=float, copy=True)
    state["previous"] = factor
    begin = state["begin"]

    if len(frames) == 1:
        deplacement = np.asarray(frames[0], dtype=float)
        relPosition = deplacement[:3] * factor
        relRotation = Slerp([0, 1], R.from_quat([[0, 0, 0, 1], deplacement[3:]]))(factor)
    else:
        i, j, local = findKeyframes(dt, factor)
        if j < i:
            j, local = i, 0.0
        a = np.asarray(frames[i], dtype=float)
        b = np.asarray(frames[j], dtype=float)
        relPosition = LinearRamp(a[:3], b[:3], local)
        relRotation = Slerp([0, 1], R.from_quat([a[3:], b[3:]]))(local)

    position, rotation = composePose(begin, relPosition, relRotation)
    with mo.position.writeableArray() as w:
        w[0][:3] = position
        w[0][3:] = rotation


def relativeRootFrames(anim):
    roots = np.array([f["root"] for f in anim["frames"]], dtype=float)
    rotation0 = R.from_quat(roots[0, 3:])
    relPositions = rotation0.inv().apply(roots[:, :3] - roots[0, :3])
    relRotations = (rotation0.inv() * R.from_quat(roots[:, 3:])).as_quat()
    return np.hstack([relPositions, relRotations]).tolist()


class AnimationController(Sofa.Core.Controller):
    def __init__(self, target, goals, manager, fixed=False, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.name = "AnimationController"
        self.done = False
        self.fixed = fixed
        self.target = target
        self.goals = goals
        self.manager = manager
        self.index = 0
        self.lastKey = ""
        self.currentSpotAnim = None
        self.currentTargetAnim = None
        self.animations = loadAnimations()
        self.animationsTarget = {key: [[0, 0, 0, 0, 0, 0, 1]] for key in self.animations}
        for key, anim in self.animations.items():
            if len(anim["frames"]) > 1:
                if hasRootFrames(anim):
                    self.animationsTarget[key] = relativeRootFrames(anim)
                else:
                    arrfl = np.asarray([f["fl"] for f in anim["frames"]])
                    x = np.mean(abs(np.min(arrfl[:, 0]) - np.max(arrfl[:, 0])))
                    self.animationsTarget[key] = [[x, 0, 0, 0, 0, 0, 1]]

    def onKeypressedEvent(self, event):
        key = list(self.animations)[self.index]
        anim = self.animations[key]
        dt = keyframeTimes(anim)
        print(f"{key} animation")

        wasPlaying = self.currentSpotAnim is not None
        if wasPlaying:
            animation.animate(transition,
                            {"goals": self.goals, "anim": anim},
                            duration=1)
            self.manager.removeAnimation(self.currentSpotAnim)
            self.currentSpotAnim = None

        if not wasPlaying:
            animation.animate(spotAnimation, {"goals": self.goals, "anim": anim, "dt": dt},
                            duration=anim["duration"], mode="loop")
            self.currentSpotAnim = self.manager.animations[-1]
        else:
            animation.animate(lambda **kwargs: None,
                            {"goals": self.goals, "anim": anim, "dt": dt, "controller": self},
                            duration=1, mode="once",
                            onDone=delayTargetAnimation)

        if not self.fixed and self.lastKey != key:
            self.lastKey = key
            if self.currentTargetAnim is not None:
                self.manager.removeAnimation(self.currentTargetAnim)
            state = {"begin": None, "previous": None}
            animation.animate(targetAnimation, {"target": self.target, "frames": self.animationsTarget[key], "dt": dt, "state": state},
                              duration=anim["duration"], mode="loop")
            self.currentTargetAnim = self.manager.animations[-1]

        self.index = (self.index + 1) % len(self.animations)

    def onAnimateBeginEvent(self, event):
        if self.done:
            return
        self.done = True
        self.onKeypressedEvent("")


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
    goals.addObject('MechanicalObject', name='dofs', template='Vec3', position=positions,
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
