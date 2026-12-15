from modules.common.cloud import Cloud
from modules.common.miniskinning import SplatAssignment
from modules.sofia.sofiaSixLegs import SofiaSixLegs, disableVisual, ROTATION


def createScene(rootNode):
    from stlib3.physics.rigid import Floor

    rootNode.addObject('RequiredPlugin', pluginName=['Sofa.Component', 'Sofa.GL.Component', 'ModelOrderReduction'])
    rootNode.addObject('RequiredPlugin', pluginName=['Sofa.PointCloud'])
    rootNode.addObject('VisualStyle', displayFlags='showVisualModels showBehaviorModels showCollisionModels '
                                                   'hideBoundingCollisionModels hideForceFields '
                                                   'showInteractionForceFields hideWireframe')

    rootNode.dt = 0.01
    rootNode.gravity = [0, 0, -9810]

    rootNode.addObject('FreeMotionAnimationLoop')
    rootNode.addObject('LCPConstraintSolver', mu=1, tolerance=1.0e-15, maxIt=10000)
    rootNode.addObject('CollisionPipeline')
    rootNode.addObject('BruteForceBroadPhase')
    rootNode.addObject('BVHNarrowPhase')
    rootNode.addObject('CollisionResponse', response='FrictionContactConstraint')
    rootNode.addObject('LocalMinDistance', name='Proximity', alarmDistance=10, contactDistance=1.5)

    Floor(rootNode, name='Plane', translation=[0, 0, 10], rotation=ROTATION, color=[1.0, 0.0, 1.0],
          isAStaticObject=True, uniformScale=10)

    sofia = SofiaSixLegs(rootNode, name='sofia_reduced', reduced=True, translation=[0, 0, 70])

    rootNode.addObject("InteractiveCamera", name="camera")
    rootNode.addObject("PointCloudRenderer", name="renderer", camera=rootNode.camera.linkpath)
    cloud = rootNode.addChild(Cloud("robot", "splats/robot.ply"))
    rootNode.addObject(SplatAssignment(cloud, frames=sofia.rigidBody.allPoints.dofs.position))
    disableVisual(sofia)


    return rootNode
