import numpy as np
from scipy.spatial.transform import Rotation as R
from splib3 import animation

from modules.spot.inverse import addSlidingActuator, addTarget, addRootJointEffector


def targetAnimation(target, factor):
    with target.position.writeableArray() as w:
        w[0][3:7] = R.from_euler('xyz', [360 * factor, 360 * factor, 360 * factor], degrees=True).as_quat()
        w[0][:3] = [np.cos(factor) - 0.5, 0, 0]

def addCube(simulation, name="SpotRobot"):
    cube = simulation.addChild(name)
    cube.addObject('GenericConstraintCorrection', linearSolver=simulation.solver.linkpath, ODESolver=simulation.EulerImplicitIntegrationScheme.linkpath)
    cube.addObject('MechanicalObject', template='Rigid3', position=[-1, 0, 0, 0, 0, 0, 1])

    visual = cube.addChild('Visu')
    visual.addObject('MeshOBJLoader', filename='mesh/cube.obj', scale=0.1)
    visual.addObject('OglModel', src='@MeshOBJLoader')
    visual.addObject('RigidMapping')
    return cube

def setupCube(rootnode, simulation, name="SpotRobot"):
    robot = addCube(simulation, name)
    addSlidingActuator(robot)

    target = addTarget(rootnode)
    addRootJointEffector(robot, target)
    animation.animate(targetAnimation, {"target" : target.MechanicalObject}, mode="pingpong", duration=10)