import argparse
import json

import numpy as np


def segmentError(values, times, a, b):
    u = (times[a + 1:b] - times[a]) / (times[b] - times[a])
    interpolated = (1 - u)[:, None] * values[a] + u[:, None] * values[b]
    return np.abs(values[a + 1:b] - interpolated).max(initial=0.0)


def decimate(values, times, tolerance):
    keep = [0]
    i, n = 0, len(values)
    while i < n - 1:
        j = i + 1
        while j + 1 < n and segmentError(values, times, i, j + 1) <= tolerance:
            j += 1
        keep.append(j)
        i = j
    return keep


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("files", nargs="+")
    parser.add_argument("--tolerance", type=float, default=0.01)
    args = parser.parse_args()

    for path in args.files:
        with open(path) as f:
            anim = json.load(f)
        frames = anim["frames"]
        names = list(frames[0]["joints"])
        times = np.array([frame["t"] for frame in frames])
        values = np.array([[frame["joints"][name] for name in names] for frame in frames])
        keep = decimate(values, times, args.tolerance)
        anim["frames"] = [frames[k] for k in keep]
        with open(path, "w") as f:
            json.dump(anim, f, indent=2, ensure_ascii=False)
            f.write("\n")
        print(f"{path}: {len(frames)} -> {len(keep)} keys")


if __name__ == "__main__":
    main()
