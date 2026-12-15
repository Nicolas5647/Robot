import Sofa

from modules.spot.inverse import addJointActuator, addGoals, addEffector, addTarget, addRootJointEffector
from modules.spot.animation import LEGS

def setupCollision(rootnode, simulation, position=[0, 0, 0, 0, 0, 0, 1], name="SpotRobot"):
    spot = simulation.getChild(name)
    robot = spot.Robot
    joints = robot.Joints

    addJointActuator(robot, maxAngleVariation=0.1)
    robot.addObject('RestShapeSpringsForceField', name="jointSprings", template="Vec1", stiffness=3000)

    addFootCollision(joints)

    target = addTarget(rootnode, position)
    goals = addGoals(target)
    addEffector(robot, goals, weight=5)
    addRootJointEffector(joints.root_joint, target.MechanicalObject, weight=10)
    return target, goals


def addFootCollision(joints, radius=0.05):
    for leg in LEGS:
        foot = joints.getChild(leg + ".kn").addChild("FootCollision")
        foot.addObject('MechanicalObject', template='Vec3', position=[0, 0, -0.35], showObject=True, showObjectScale=0.05)
        foot.addObject('SphereCollisionModel', radius=radius, group=1)
        foot.addObject('RigidMapping')


def addFloor(rootnode, position=[0., 0., -0.45], rotation=[90., 0., 0.], scale=0.1):
    floor = rootnode.addChild("floor")

    floor.addObject('MechanicalObject', name="mstate", template="Rigid3", translation2=position,
                    rotation2=rotation, showObjectScale=scale)
    floor.addObject('UniformMass', name="mass", totalMass=10)

    floorCollis = floor.addChild('collision')
    floorCollis.addObject('MeshOBJLoader', name="loader", filename="mesh/floor.obj", triangulate="true", scale=scale)
    floorCollis.addObject('MeshTopology', src="@loader")
    floorCollis.addObject('MechanicalObject')
    floorCollis.addObject('TriangleCollisionModel', moving=False, simulated=False)
    floorCollis.addObject('LineCollisionModel', moving=False, simulated=False)
    floorCollis.addObject('PointCollisionModel', moving=False, simulated=False)
    floorCollis.addObject('RigidMapping')

    floorVisu = floor.addChild("VisualModel")
    floorVisu.loader = floorVisu.addObject('MeshOBJLoader', name="loader", filename="mesh/floor.obj")
    floorVisu.addObject('OglModel', name="model", src="@loader", scale3d=[scale]*3, color=[1., 1., 1.], updateNormals=False)
    floorVisu.addObject('RigidMapping')