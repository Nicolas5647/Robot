from numpy import subtract, array
from splib3.numerics import transformPosition, TRS_to_matrix, Quat

from modules.common.paths import MESHES as meshPath
from modules.sofia.sofiaLeg import SofiaLeg
from modules.sofia.reducedSofiaLeg import Reduced_SofiaLeg
from modules.sofia.sofiaController import SofiaController, SofiaLegController

LEG_ANCHORS = [[-90, -30,   75],
               [-90, -30,  -75],
               [ 90, -30,   75],
               [ 90, -30,  -75],
               [  0, -30, -90],
               [  0, -30,  90]]
LEG_OFFSETS = [40, 0, 40, 0, 40, 0]
IDENTITY_QUAT = [0, 0, 0, 1]
ROTATION = [90.0, 0.0, 0.0]


def SofiaSixLegs(attachedTo,
                 name="Sofia",
                 rotation=ROTATION,
                 translation=[0.0, 0.0, 0.0],
                 scale=[1.0, 1.0, 1.0],
                 surfaceMeshFileName=False,
                 surfaceColor=[1.0, 1.0, 1.0],
                 reduced=False):
    """
    Six-legged robot: a rigid body carrying six deformable (optionally reduced) legs.

    Args:
        attachedTo (Sofa.Node): parent node.
        name (str): name of the created node.
        rotation (vec3f): Euler rotation of the robot (the legs are modelled Y-up, Z_UP stands it on the XY plane).
        translation (vec3f): translation of the robot.
        scale (vec3f): scale of the robot.
        surfaceMeshFileName (str): surface mesh of each leg simulation node (False for none).
        surfaceColor (vec3f): color of the mapped leg visuals.
        reduced (bool): use the reduced (MOR) leg model.
    """
    sofia = attachedTo.addChild(name)
    trs = TRS_to_matrix(translation, eulerRotation=rotation, scale=scale)

    bodyPosition = transformPosition([0, 15, 0], trs).tolist()
    legWorldPositions = [transformPosition(p, trs).tolist() for p in LEG_ANCHORS]

    legOrientation = list(Quat.createFromEuler(rotation, inDegree=True))
    framePosition = []
    for p in legWorldPositions:
        framePosition += subtract(p, bodyPosition).tolist() + legOrientation

    gravity = array(attachedTo.getRoot().gravity.value)
    localGravity = Quat(legOrientation).getMatrix().T.dot(gravity)

    body = sofia.addChild('rigidBody')
    body.addObject('EulerImplicitIntegrationScheme', name='odesolver', firstOrder=False)
    body.addObject('PCGLinearSolver', name='linearSolver', iterations=2, tolerance=1.0e-18, preconditioner='@preconditioner')
    body.addObject('SparseLDLSolver', name='preconditioner', template='CompressedRowSparseMatrixd')
    body.addObject('MechanicalObject', template='Rigid3d', name='dofs', position=bodyPosition + IDENTITY_QUAT)
    body.addObject('UniformMass', totalMass=0.5, showAxisSizeFactor=0.01)
    body.addObject('LinearSolverConstraintCorrection', linearSolver='@preconditioner')

    bodyVisual = body.addChild('visual')
    bodyVisual.addObject('MeshOBJLoader', name='loader', filename=meshPath + 'body_surf.obj',
                         scale3d=scale, rotation=rotation, translation=translation)
    bodyVisual.addObject('OglModel', name='bodyVisual', src='@loader', color='blue')
    bodyVisual.addObject('RigidMapping', globalToLocalCoords=True)

    bodyPoints = body.addChild('bodyPoints')
    bodyPoints.addObject('MechanicalObject', template='Vec3d', name='dofs', position=bodyVisual.loader.position.getLinkPath())
    bodyPoints.addObject('RigidMapping', globalToLocalCoords=True)

    frames = body.addChild('frames')
    frames.addObject('MechanicalObject', template='Rigid3d', name='frames', position=framePosition,
                     showObject=True, showObjectScale=15)
    frames.addObject('RigidMapping', mapMasses=False, mapForces=False)

    createLeg = Reduced_SofiaLeg if reduced else SofiaLeg
    legPrefix = 'reduced_leg' if reduced else 'leg'
    dt = attachedTo.getRoot().dt.value
    actuators = []
    mappedLegs = []
    for i in range(len(LEG_ANCHORS)):
        legName = legPrefix + str(i)
        leg = createLeg(sofia, name=legName, rotation=[0.0, 0.0, 0.0], scale=scale,
                        surfaceColor=[0.0, 0.0, 1.0, 0.5], surfaceMeshFileName=surfaceMeshFileName)

        if reduced:
            legRoot = sofia.getChild(legName)
            solverNode = legRoot.SofiaLeg_MOR
            actuatorNode = legRoot.SofiaLeg_actuator
        else:
            solverNode = leg
            actuatorNode = sofia.getChild(legName + '_actuator')

        solverNode.addObject('LinearSolverConstraintCorrection', linearSolver=solverNode.preconditioner.getLinkPath())

        # legs are simulated in their local frame: turn the world gravity they receive into the local one
        legMass = leg.UniformMass.totalMass.value
        leg.addObject('ConstantForceField', name='localGravity',
                      totalForce=(legMass * (localGravity - gravity)).tolist())

        actuators.append(actuatorNode.addObject(SofiaLegController(name='legController',
                                                                   actuatorState=actuatorNode.actuatorState,
                                                                   dt=dt,
                                                                   offset=LEG_OFFSETS[i])))

        mappedLeg = leg.addChild('mappedLeg' + str(i))
        frames.addChild(mappedLeg)
        mappedLeg.addObject('MeshTopology', position=leg.loader.position.getLinkPath(),
                            tetrahedra=leg.loader.tetrahedra.getLinkPath())
        mappedLeg.addObject('MechanicalObject', template='Vec3d', name='dofs')
        mappedLeg.addObject('DeformableOnRigidFrameMapping', input1=leg.tetras.getLinkPath(),
                            input2=frames.frames.getLinkPath(), output='@dofs',
                            globalToLocalCoords=False, index=i)

        visual = mappedLeg.addChild('visual')
        visual.addObject('MeshSTLLoader', name='loader', filename=meshPath + 'sofia_leg.stl')
        visual.addObject('OglModel', src='@loader', color=surfaceColor,
                         rotation=rotation, translation=legWorldPositions[i], scale3d=scale)
        visual.addObject('BarycentricMapping')

        collision = mappedLeg.addChild('collision')
        collision.addObject('MechanicalObject', template='Vec3d', name='dofs')
        collision.addObject('PointCollisionModel', color=[1, 0, 0, 1], group=1)
        collision.addObject('SubsetMapping', indices=leg.boxROICollision.indices.getLinkPath(),
                            input=mappedLeg.dofs.getLinkPath())
        mappedLegs.append((mappedLeg, leg.loader))


    allPoints = body.addChild('allPoints')
    bodyPoints.addChild(allPoints)
    for mappedLeg, _ in mappedLegs:
        mappedLeg.addChild(allPoints)
    sources = [(m.dofs, loader) for m, loader in mappedLegs] + [(bodyPoints.dofs, bodyVisual.loader)]
    indexPairs = []
    for k, (_, loader) in enumerate(sources):
        loader.init()
        for j in range(len(loader.position.value)):
            indexPairs += [k, j]
    allPoints.addObject('MechanicalObject', template='Vec3d', name='dofs')
    allPoints.addObject('SubsetMultiMapping', template='Vec3d,Vec3d',
                        input=' '.join(dofs.getLinkPath() for dofs, _ in sources),
                        output='@dofs', indexPairs=indexPairs)

    sofia.addObject(SofiaController(name='SofiaControlManager', actuators=actuators))

    return sofia

def disableVisual(robot):
    for obj in robot.objects:
        if obj.getClassName() == 'OglModel':
            obj.enable.value = False
    for child in robot.children:
        disableVisual(child)
