from modules.common.header import addHeader, addSolvers
from modules.spot.spot import setupRobot
from modules.spot.collision import addFloor, setupInverse
from modules.spot.inverse import AnimationController
from splib3 import animation


def createScene(rootnode):
    settings, modelling, simulation = addHeader(rootnode, inverse=True, withCollision=True, friction=0.8)
    rootnode.LocalMinDistance.alarmDistance = 0.2
    rootnode.LocalMinDistance.contactDistance = 0.01
    rootnode.LocalMinDistance.angleCone = 0.01
    manager = animation.AnimationManager(rootnode)
    rootnode.addObject(manager)

    addSolvers(simulation, rayleighMass=1, rayleighStiffness=0.01)
    rootnode.VisualStyle.displayFlags = ["showVisual", "showDetectionOutputs", "showCollisionModels"]

    rootnode.addObject("InteractiveCamera", name="camera")
    rootnode.addObject("PointCloudRenderer", name="renderer", camera=rootnode.camera.linkpath)

    standing = [0, 0, -0.0365, 0, 0, 0, 1]
    robot, cloud = setupRobot(rootnode, simulation, position=standing, withCollision=True)

    target, goals = setupInverse(rootnode, simulation, position=standing)
    rootnode.addObject(AnimationController(target, goals, manager, fixed=False, folder="data/animation/reverse",
                                             posture=robot.dofs))

    addFloor(rootnode)
    #rootnode.addChild(Cloud("test", "splats/Industrial-style_room_with_various_equipment.ply", max_sh_degree=0))
