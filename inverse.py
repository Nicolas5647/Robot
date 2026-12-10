from modules.common.header import addHeader, addSolvers
from modules.spot.spot import setupRobot
from modules.spot.inverse import setupInverse, AnimationController
from splib3 import animation


def createScene(rootnode):
    settings, modelling, simulation = addHeader(rootnode, inverse=True)
    rootnode.ConstraintSolver.epsilon = 1e-3
    manager = animation.AnimationManager(rootnode)
    rootnode.addObject(manager)

    rootnode.addObject("InteractiveCamera", name="camera")
    rootnode.addObject("PointCloudRenderer", name="renderer", camera=rootnode.camera.linkpath)

    addSolvers(simulation, rayleighStiffness=0)
    rootnode.VisualStyle.displayFlags = ["showVisual"]

    robot, cloud = setupRobot(rootnode, simulation)
    target, goals = setupInverse(rootnode, simulation, fixed=True)
    rootnode.addObject(AnimationController(target, goals, manager, fixed=True))
