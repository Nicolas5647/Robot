import json
import os

import numpy as np

from modules.common.paths import DATA

FOLDER = os.path.join(DATA, "animation", "reverse")
LEGS = ["fl", "fr", "hl", "hr"]


def LinearRamp(beginValue=0.0, endValue=1.0, scale=0.5):
    begin = np.asarray(beginValue, dtype=float)
    end = np.asarray(endValue, dtype=float)
    return (end - begin) * scale + begin


def findKeyframes(dt, factor):
    i = 0
    while i < len(dt) - 1 and dt[i + 1] <= factor:
        i += 1
    j = i + 1 if i < len(dt) - 1 else 0
    span = (dt[j] if j > i else 1.0) - dt[i]
    local = (factor - dt[i]) / span if span > 0 else 0.0
    return i, j, min(max(local, 0.0), 1.0)


def loadAnimations(folder=FOLDER):
    animations = {}
    for name in os.listdir(folder):
        with open(os.path.join(folder, name), "r", encoding="UTF-8") as file:
            animations[name[:-5]] = json.load(file)
    return animations


def keyframeTimes(anim):
    duration = anim["duration"]
    return [f["t"] / duration if duration != 0 else f["t"] for f in anim["frames"]]


def feetAt(anim, dt, factor):
    # Positions des pieds (fl, fr, hl, hr) dans le repère du root
    i, j, local = findKeyframes(dt, factor)
    return np.array([LinearRamp(anim["frames"][i][leg], anim["frames"][j][leg], local) for leg in LEGS])


def hasRootFrames(anim):
    return len(anim["frames"]) > 0 and all("root" in f for f in anim["frames"])
