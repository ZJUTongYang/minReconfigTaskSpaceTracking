"""Compare the Octave stand-ins with Pinocchio (kinematics) and Coal (collision).

Usage: compare.py samples.csv ur5_robot.urdf
"""
import sys

import coal
import numpy as np
import pinocchio as pin

# Cylinders of manipulator/setUpCollisionDetection.m: link, radius, length, z offset
CYLINDERS = [
    ("upper_arm_link", 0.07, 0.54, 0.22),
    ("forearm_link", 0.04, 0.48, 0.18),
    ("wrist_2_link", 0.04, 0.11, -0.01),
    ("tool0", 0.04, 0.04, -0.12),
]


def shift(z):
    return pin.SE3(np.eye(3), np.array([0.0, 0.0, z]))


def distance(shape_a, pose_a, shape_b, pose_b):
    result = coal.DistanceResult()
    return coal.distance(
        shape_a, coal.Transform3s(pose_a.rotation, pose_a.translation),
        shape_b, coal.Transform3s(pose_b.rotation, pose_b.translation),
        coal.DistanceRequest(), result)


def main():
    samples = np.loadtxt(sys.argv[1], delimiter=",")
    model = pin.buildModelFromUrdf(sys.argv[2])
    data = model.createData()
    ball = (coal.Sphere(0.05), pin.SE3(np.eye(3), np.array([0.3, 0.0, 0.3])))
    ground = (coal.Box(1.2, 1.2, 0.01), shift(-0.1))
    shapes = [coal.Cylinder(r, length) for _, r, length, _ in CYLINDERS]
    worst = 0.0
    wrong = []
    hits = np.zeros(2, int)
    for row in samples:
        pin.framesForwardKinematics(model, data, row[:6])
        tool = data.oMf[model.getFrameId("tool0")].homogeneous[:3]
        worst = max(worst, np.abs(tool.ravel() - row[6:18]).max())
        poses = [data.oMf[model.getFrameId(c[0])] * shift(c[3]) for c in CYLINDERS]
        own = min(distance(shapes[i], poses[i], shapes[j], poses[j])
                  for i in range(4) for j in range(i + 1, 4) if (i, j) != (0, 1))
        env = min(distance(s, p, *obstacle)
                  for s, p in zip(shapes, poses) for obstacle in (ball, ground))
        hits += [own <= 0, env <= 0]
        for mine, dist in ((row[18], own), (row[19], env)):
            if bool(mine) != (dist <= 0):
                wrong.append(dist)
    print(f"[crosscheck] {len(samples)} configurations, "
          f"{hits[0]} in self collision, {hits[1]} hitting the scene")
    print(f"[crosscheck] tool0 pose: largest difference from Pinocchio {worst:.2g}")
    print(f"[crosscheck] collision: {len(wrong)} disagreements with Coal"
          + (f", largest |distance| {np.abs(wrong).max():.2g} m" if wrong else ""))
    passed = worst < 1e-9 and all(abs(d) < 1e-6 for d in wrong)
    print(f"[crosscheck] RESULT: {'PASS' if passed else 'FAIL'}")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
