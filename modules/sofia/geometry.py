from numpy import add, subtract
from splib3.numerics import transformPosition, transformPositions, TRS_to_matrix


def TRSinOrigin(positions, modelPosition, translation, rotation, scale=[1.0, 1.0, 1.0]):
    posOrigin = subtract(positions, modelPosition)
    if any(isinstance(el, list) for el in positions):
        posOriginTRS = transformPositions(posOrigin, translation, eulerRotation=rotation, scale=scale)
    else:
        posOriginTRS = transformPosition(posOrigin, TRS_to_matrix(translation, eulerRotation=rotation, scale=scale))
    return add(posOriginTRS, modelPosition).tolist()


def newBox(positions, modelPosition, translation, rotation, offset, scale=[1.0, 1.0, 1.0]):
    pos = TRSinOrigin(positions, modelPosition, translation, rotation, scale)
    offset = transformPositions([offset], eulerRotation=rotation, scale=scale)[0]
    return add(pos, offset).tolist()
