from math import pi
import Sofa
import numpy as np
try:
    import Sofa.ImGui as MyGui
except ImportError:
    MyGui = None

from modules.common.cloud import Cloud
from modules.common.miniskinning import SplatAssignment
from modules.spot.robot import SpotRobot
from modules.spot.robotconfigurations import ControlJointValue ,spot_ctrl_joint_infos as spotInitConfiguration


def setupRobot(rootnode, simulation, position=[0, 0, 0, 0, 0, 0, 1], name="SpotRobot", withConstraint=False, withCloud=True, withCollision=False):
    spot = simulation.addChild(SpotRobot("data/model.urdf", freeFlyer=True, name=name, withCollision=withCollision))
    robot = spot.Robot
    robot.Joints.universe.activated = False
    jointNodes = [n for n in robot.Joints.children if n.name.value not in ("universe", "root_joint")]
    positions = np.copy(robot.dofs.position.value)
    constraints = addJointConstraint(robot, jointNodes, positions)

    cloud = None
    if withCloud:
        zero = np.copy(robot.dofs.position.value)
        robot.dofs.position = positions.tolist()
        cloud = addCloud(rootnode, robot)
        robot.dofs.position = zero
        disableVisual(robot)

    if not withConstraint:
        removeConstraint(robot, constraints)

    freeFlyer = spot.RootJoint.getObject("Free-Flyer")
    freeFlyer.position = [position]
    freeFlyer.rest_position = [position]
    
    names = [n.name.value for n in robot.Joints.children if n.name.value not in ("universe", "root_joint")]
    pose = [[spotInitConfiguration[n].pos_desired if n in spotInitConfiguration else 0.] for n in names]
    robot.dofs.position = pose
    robot.dofs.rest_position = pose
    return robot, cloud


def addJointConstraint(robot, jointNodes, positions):
    constraints = []
    for i in range(len(positions)):
        jointName = jointNodes[i].name.value
        value = spotInitConfiguration.get(jointName, ControlJointValue()).pos_desired
        positions[i] = value
        joint = robot.addObject('JointConstraint', template='Vec1', name=jointName, index=i,
                                valueType="displacement", value=value)
        constraints.append(joint)
        if MyGui is not None:
            MyGui.MyRobotWindow.addSetting(jointName, joint.value, -pi, pi)
    return constraints


def removeConstraint(robot, constraints):
    for c in constraints:
        robot.removeObject(c)


def disableVisual(robot):
    for link in robot.Joints.children:
        if hasattr(link, 'Visual'):
            for vis in link.Visual.children:
                vis.visualModel.enable.value = False


def jointMeshes(robot):
    meshes = []
    for node in robot.Joints.children:
        if not hasattr(node, 'jointMapping') or not hasattr(node, 'Visual'):
            continue
        index = node.jointMapping.index.value
        for vis in node.Visual.children:
            if not vis.name.value.endswith("hip_0"):
                meshes.append((vis.visualModel.position.value, vis.visualModel.triangles.value, index))
    return meshes


def addCloud(rootnode, robot, filename="splats/spot_export.ply"):
    cloud = rootnode.addChild(Cloud("cloud", filename))
    rootnode.init()
    meshes = jointMeshes(robot)
    rootnode.addObject(SplatAssignment(cloud, frames=robot.Joints.jointsDof.position,
                                       anchors=meshes))
    return cloud    
