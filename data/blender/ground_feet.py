import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from modules.spot.animation import LEGS
from modules.spot.inverse import LegKinematics

SUFFIXES = (".hx", ".hy", ".kn")


def candidates(feet):
    result = []
    for swing in range(len(feet)):
        a, b, c = np.delete(feet, swing, axis=0)
        normal = np.cross(b - a, c - a)
        if normal[2] < 0:
            normal = -normal
        normal /= np.linalg.norm(normal)
        result.append((normal, (feet - a) @ normal))
    return result


def groundHeights(feet, contact):
    options = [candidates(p) for p in feet]
    start = int(np.argmin([min(np.abs(h).max() for _, h in o) for o in options]))
    heights = np.zeros(feet.shape[:2])
    normal = min(options[start], key=lambda c: np.abs(c[1]).max())[0]
    for k in range(len(feet)):
        index = (start + k) % len(feet)
        valid = [c for c in options[index] if c[1].min() > -contact] or options[index]
        normal, heights[index] = max(valid, key=lambda c: c[0] @ normal)
    heights[heights < contact] = 0.0
    return heights


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("file")
    parser.add_argument("--ground", type=float, default=None)
    parser.add_argument("--contact", type=float, default=0.002)
    args = parser.parse_args()

    with open(args.file) as f:
        anim = json.load(f)
    kin = LegKinematics()
    frames = anim["frames"]
    feet = np.array([[kin.foot(leg, [f["joints"][leg + s] for s in SUFFIXES]) for leg in LEGS] for f in frames])
    heights = groundHeights(feet, args.contact)
    ground = args.ground if args.ground is not None else float(np.mean(feet[:, :, 2][heights == 0.0]))

    worst = 0.0
    for frame, points, lift in zip(frames, feet, heights):
        for i, leg in enumerate(LEGS):
            target = np.array([points[i, 0], points[i, 1], ground + lift[i]])
            guess = np.array([frame["joints"][leg + s] for s in SUFFIXES])
            q = kin.solve(leg, target, guess)
            worst = max(worst, np.linalg.norm(kin.foot(leg, q) - target))
            for s, value in zip(SUFFIXES, q):
                frame["joints"][leg + s] = round(float(value), 4)

    with open(args.file, "w") as f:
        json.dump(anim, f, indent=2, ensure_ascii=False)
        f.write("\n")
    print(f"sol a z={ground:.4f}, ecart avant correction {1000 * np.ptp(feet[:, :, 2][heights == 0.0]):.1f} mm, "
          f"erreur IK max {1000 * worst:.2f} mm, levee max {1000 * heights.max():.1f} mm")


if __name__ == "__main__":
    main()
