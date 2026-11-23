#!/usr/bin/env python3

import argparse
import math


DEFAULT_JOINT_POSITIONS = (
    1.2415121690699635,
    0.25463492790112063,
    -1.5619516289005873,
    1.1591134508278014,
    -0.0013351644159609322,
    0.78679331654841,
    -0.019264515144579164,
)

JOINT_ORIGINS = (
    (0.0, -0.0625, 0.0),
    (0.0, -0.0600000000000001, 0.0),
    (0.0, 0.0, -0.06625000000000079),
    (0.0, 0.0, -0.15375),
    (0.0, 0.0, -0.0955000000000005),
    (0.0, 0.0, -0.120499999999998),
    (0.0, 0.0, 0.0),
)

JOINT_AXES = (
    (0.0, -1.0, 0.0),
    (-1.0, 0.0, 0.0),
    (0.0, 0.0, -1.0),
    (0.0, -1.0, 0.0),
    (0.0, 0.0, -1.0),
    (0.0, 1.0, 0.0),
    (1.0, 0.0, 0.0),
)


def multiply(left, right):
    return [
        [sum(left[row][index] * right[index][column] for index in range(4)) for column in range(4)]
        for row in range(4)
    ]


def translation(vector):
    return [
        [1.0, 0.0, 0.0, vector[0]],
        [0.0, 1.0, 0.0, vector[1]],
        [0.0, 0.0, 1.0, vector[2]],
        [0.0, 0.0, 0.0, 1.0],
    ]


def axis_angle(axis, angle):
    x, y, z = axis
    cosine = math.cos(angle)
    sine = math.sin(angle)
    one_minus_cosine = 1.0 - cosine
    return [
        [
            cosine + x * x * one_minus_cosine,
            x * y * one_minus_cosine - z * sine,
            x * z * one_minus_cosine + y * sine,
            0.0,
        ],
        [
            y * x * one_minus_cosine + z * sine,
            cosine + y * y * one_minus_cosine,
            y * z * one_minus_cosine - x * sine,
            0.0,
        ],
        [
            z * x * one_minus_cosine - y * sine,
            z * y * one_minus_cosine + x * sine,
            cosine + z * z * one_minus_cosine,
            0.0,
        ],
        [0.0, 0.0, 0.0, 1.0],
    ]


def matrix_to_quaternion(matrix):
    rotation = [row[:3] for row in matrix[:3]]
    trace = rotation[0][0] + rotation[1][1] + rotation[2][2]

    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        qw = 0.25 * scale
        qx = (rotation[2][1] - rotation[1][2]) / scale
        qy = (rotation[0][2] - rotation[2][0]) / scale
        qz = (rotation[1][0] - rotation[0][1]) / scale
    elif rotation[0][0] > rotation[1][1] and rotation[0][0] > rotation[2][2]:
        scale = math.sqrt(1.0 + rotation[0][0] - rotation[1][1] - rotation[2][2]) * 2.0
        qw = (rotation[2][1] - rotation[1][2]) / scale
        qx = 0.25 * scale
        qy = (rotation[0][1] + rotation[1][0]) / scale
        qz = (rotation[0][2] + rotation[2][0]) / scale
    elif rotation[1][1] > rotation[2][2]:
        scale = math.sqrt(1.0 + rotation[1][1] - rotation[0][0] - rotation[2][2]) * 2.0
        qw = (rotation[0][2] - rotation[2][0]) / scale
        qx = (rotation[0][1] + rotation[1][0]) / scale
        qy = 0.25 * scale
        qz = (rotation[1][2] + rotation[2][1]) / scale
    else:
        scale = math.sqrt(1.0 + rotation[2][2] - rotation[0][0] - rotation[1][1]) * 2.0
        qw = (rotation[1][0] - rotation[0][1]) / scale
        qx = (rotation[0][2] + rotation[2][0]) / scale
        qy = (rotation[1][2] + rotation[2][1]) / scale
        qz = 0.25 * scale

    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    return qx / norm, qy / norm, qz / norm, qw / norm


def forward_kinematics(joint_positions):
    if len(joint_positions) != 7:
        raise ValueError("expected exactly 7 joint positions in radians")

    transform = [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
    for origin, axis, position in zip(JOINT_ORIGINS, JOINT_AXES, joint_positions):
        transform = multiply(transform, multiply(translation(origin), axis_angle(axis, position)))

    position = tuple(transform[index][3] for index in range(3))
    return position, matrix_to_quaternion(transform)


def main():
    parser = argparse.ArgumentParser(
        description="Calculate world pose of openarm_right_link7 from seven joint positions in radians."
    )
    parser.add_argument(
        "positions",
        nargs="*",
        type=float,
        metavar="JOINT_RAD",
        help="joint1 ... joint7 positions in radians; defaults to the supplied calibration pose",
    )
    args = parser.parse_args()
    joint_positions = tuple(args.positions) if args.positions else DEFAULT_JOINT_POSITIONS
    position, quaternion = forward_kinematics(joint_positions)

    print("frame: world -> openarm_right_link7")
    print("position_m:")
    print(f"  x: {position[0]:.15f}")
    print(f"  y: {position[1]:.15f}")
    print(f"  z: {position[2]:.15f}")
    print("quaternion_xyzw:")
    print(f"  qx: {quaternion[0]:.15f}")
    print(f"  qy: {quaternion[1]:.15f}")
    print(f"  qz: {quaternion[2]:.15f}")
    print(f"  qw: {quaternion[3]:.15f}")
    print(
        "xyz_qxyzw: "
        + " ".join(f"{value:.15f}" for value in (*position, *quaternion))
    )


if __name__ == "__main__":
    main()
