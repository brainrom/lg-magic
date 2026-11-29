#!/usr/bin/env python3
"""Convert LG Magic airmouse calibration to the kernel v2 blob.

The kernel reads only the 108-byte little-endian fixed-point record described
below.  Values are signed 16.16 fixed-point numbers stored in 32 bits.  This
tool accepts calibration JSON, the old 40-byte v1 blob and the even older
eight-float legacy blob, and always writes v2.

JSON gyro.scale is deg/s per count by default; v2 stores rad/s per count.
An optional top-level "dt" is the report period in seconds; zero or absent
writes the 10 ms default.
"""

import argparse
import json
import math
import struct
import sys

import numpy as np

MAGIC = b"LGC2"
VERSION = 1
MAGIC_V2 = b"LGC3"
VERSION_V2 = 2
Q16_SHIFT = 16
Q16_ONE = 1 << Q16_SHIFT
INT32_MIN = -(1 << 31)
INT32_MAX = (1 << 31) - 1

# magic, version, size, gyro_bias[3], gyro_scale[3], alpha, mouse_k
BLOB_STRUCT = struct.Struct("<4sHH8i")
BLOB_SIZE = BLOB_STRUCT.size
# magic, version, size, gyro_bias[3], gyro_matrix[9], accel_bias[3],
# accel_matrix[9], sample_dt
BLOB_V2_STRUCT = struct.Struct("<4sHH25i")
BLOB_V2_SIZE = BLOB_V2_STRUCT.size
LEGACY_SIZE = 32

BIAS_LIMIT = 100.0
SCALE_LIMIT = 10.0
MATRIX_LIMIT = 10.0
DT_MIN = 65 / Q16_ONE
DT_MAX = 6554 / Q16_ONE
DEFAULT_DT = 0.01

assert BLOB_SIZE == 40
assert BLOB_V2_SIZE == 108


def to_q16(value):
    """Convert a float to signed Q16.16, rounding half away from zero."""
    value = float(value)
    if not math.isfinite(value):
        raise ValueError(f"calibration value is not finite: {value!r}")

    scaled = value * Q16_ONE
    if not math.isfinite(scaled):
        raise ValueError(f"calibration value does not fit in Q16.16: {value!r}")

    if scaled >= 0:
        rounded = int(math.floor(scaled + 0.5))
    else:
        rounded = int(math.ceil(scaled - 0.5))

    if not INT32_MIN <= rounded <= INT32_MAX:
        raise ValueError(f"calibration value does not fit in signed Q16.16: {value!r}")

    return rounded


def from_q16(value):
    return value / Q16_ONE


def _vector(name, values, limit, positive=False):
    try:
        vector = np.asarray(values, dtype=float)
    except (TypeError, ValueError):
        raise ValueError(f"{name} must contain exactly 3 numbers") from None
    if vector.shape != (3,):
        raise ValueError(f"{name} must contain exactly 3 numbers")
    if not np.isfinite(vector).all():
        raise ValueError(f"{name} must be finite")
    if positive:
        if np.any(vector <= 0.0) or np.any(vector > limit):
            raise ValueError(f"{name} must be finite and within (0, {limit:g}]")
    elif np.any(np.abs(vector) > limit):
        raise ValueError(f"{name} must be finite and within +/-{limit:g}")
    return vector


def _matrix(name, values):
    try:
        matrix = np.asarray(values, dtype=float)
    except (TypeError, ValueError):
        raise ValueError(f"{name} must contain exactly 9 numbers") from None
    if matrix.shape == (3, 3):
        pass
    elif matrix.size == 9:
        matrix = matrix.reshape(3, 3)
    else:
        raise ValueError(f"{name} must contain exactly 9 numbers")
    if not np.isfinite(matrix).all():
        raise ValueError(f"{name} must be finite")
    if np.any(np.abs(matrix) > MATRIX_LIMIT):
        raise ValueError(f"{name} values must be within +/-{MATRIX_LIMIT:g}")
    return matrix


def _sample_dt(value):
    value = DEFAULT_DT if value is None else float(value)
    if value == 0.0:
        value = DEFAULT_DT
    if not math.isfinite(value) or not DT_MIN <= value <= DT_MAX:
        raise ValueError("dt must be within 1..100 ms, or zero for the default")
    return value


def _reconstruct(matrix, rotation=None):
    """Return a proper rotation and that rotation times the column scales."""
    matrix = np.asarray(matrix, dtype=float).reshape(3, 3)
    if np.linalg.det(matrix) <= 0.0:
        raise ValueError("calibration matrix must have a positive determinant")

    scales = np.linalg.norm(matrix, axis=0)
    if not np.isfinite(scales).all() or np.any(scales <= 0.0):
        raise ValueError("calibration matrix has a zero column")

    if rotation is None:
        left, _, right = np.linalg.svd(matrix)
        rotation = left @ right
    return rotation, rotation * scales


def _gyro_matrix_from_scale(scale, rotation):
    return np.asarray(rotation, dtype=float) * np.asarray(scale, dtype=float)


def build_blob_v2(gyro_bias, gyro_matrix, accel_bias, accel_matrix,
                  sample_dt=DEFAULT_DT):
    """Build a version 2 calibration blob from float values."""
    gyro_bias = _vector("gyro_bias", gyro_bias, BIAS_LIMIT)
    accel_bias = _vector("accel_bias", accel_bias, BIAS_LIMIT)
    gyro_matrix = _matrix("gyro_matrix", gyro_matrix)
    accel_matrix = _matrix("accel_matrix", accel_matrix)
    sample_dt = _sample_dt(sample_dt)

    return BLOB_V2_STRUCT.pack(
        MAGIC_V2, VERSION_V2, BLOB_V2_SIZE,
        *(to_q16(value) for value in gyro_bias),
        *(to_q16(value) for value in gyro_matrix.ravel()),
        *(to_q16(value) for value in accel_bias),
        *(to_q16(value) for value in accel_matrix.ravel()),
        to_q16(sample_dt),
    )


def parse_blob_v2(data):
    """Parse a version 2 blob; returns Q16.16 integers."""
    if len(data) < BLOB_V2_SIZE:
        raise ValueError(f"calibration blob is too short: {len(data)} bytes")

    magic, version, size, *values = BLOB_V2_STRUCT.unpack_from(data)
    if magic != MAGIC_V2:
        raise ValueError(f"bad calibration magic: {magic!r}")
    if version != VERSION_V2:
        raise ValueError(f"unsupported calibration version: {version}")
    if size != BLOB_V2_SIZE:
        raise ValueError(f"unexpected calibration size in header: {size}")

    return {
        "gyro_bias": values[0:3],
        "gyro_matrix": values[3:12],
        "accel_bias": values[12:15],
        "accel_matrix": values[15:24],
        "dt": values[24],
    }


def parse_v1_blob(data):
    """Parse the gyro-only v1 blob; returns Q16.16 bias and scale."""
    if len(data) < BLOB_SIZE:
        raise ValueError(f"calibration blob is too short: {len(data)} bytes")

    magic, version, size, *values = BLOB_STRUCT.unpack_from(data)
    if magic != MAGIC:
        raise ValueError(f"bad calibration magic: {magic!r}")
    if version != VERSION:
        raise ValueError(f"unsupported calibration version: {version}")
    if size != BLOB_SIZE:
        raise ValueError(f"unexpected calibration size in header: {size}")

    return values[0:3], values[3:6]


def parse_legacy_blob(data, byteorder="little"):
    """Parse the old 8 x IEEE-754 binary32 blob."""
    if len(data) < LEGACY_SIZE:
        raise ValueError(f"legacy calibration blob is too short: {len(data)} bytes")

    endian = {"little": "<", "big": ">"}[byteorder]
    return struct.unpack(endian + "3f3fff", data[:LEGACY_SIZE])


def load_json_data(data):
    data = json.loads(data)
    if not isinstance(data, dict):
        raise ValueError("JSON: top level value must be an object")

    gyro = data.get("gyro")
    if not isinstance(gyro, dict):
        raise ValueError("JSON: gyro section is missing")

    gyro_bias = _vector("gyro.bias", gyro.get("bias"), BIAS_LIMIT)
    gyro_scale = gyro.get("scale")
    if gyro_scale is not None:
        gyro_scale = _vector("gyro.scale", gyro_scale, SCALE_LIMIT,
                             positive=True)
    gyro_matrix = gyro.get("matrix")
    if gyro_matrix is not None:
        gyro_matrix = _matrix("gyro.matrix", gyro_matrix)
    if gyro_scale is None and gyro_matrix is None:
        raise ValueError("JSON: gyro.scale or gyro.matrix is required")

    sample_dt = _sample_dt(data.get("dt"))

    accel = data.get("accel")
    accel_bias = None
    accel_matrix = None
    if accel is not None and not isinstance(accel, dict):
        raise ValueError("JSON: accel section must be an object")
    if accel and (accel.get("bias") or accel.get("matrix")):
        accel_bias = _vector("accel.bias", accel.get("bias"), BIAS_LIMIT)
        accel_matrix = accel.get("matrix")
        if accel_matrix is None:
            raise ValueError("JSON: accel.matrix is required when accel is present")
        accel_matrix = _matrix("accel.matrix", accel_matrix)

    return {
        "gyro_bias": gyro_bias,
        "gyro_scale": gyro_scale,
        "gyro_matrix": gyro_matrix,
        "accel_bias": accel_bias,
        "accel_matrix": accel_matrix,
        "dt": sample_dt,
    }


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Convert airmouse calibration to the v2 kernel blob.")
    parser.add_argument("input_file",
                        help="input JSON file, v1 blob, or legacy blob with --from-legacy")
    parser.add_argument("output_file", help="output v2 calibration blob")
    parser.add_argument("--scale-unit", choices=("deg", "rad"), default="deg",
                        help="unit of gyro.scale in JSON input (default: deg/s per count)")
    parser.add_argument("--from-legacy", action="store_true",
                        help="convert an old 8 x float32 blob instead of JSON")
    parser.add_argument("--legacy-endian", choices=("little", "big"), default="little",
                        help="byte order of the legacy blob (default: little)")

    args = parser.parse_args(argv)

    try:
        with open(args.input_file, "rb") as source:
            raw = source.read()

        accel_bias = np.zeros(3)
        accel_matrix = np.zeros((3, 3))
        sample_dt = DEFAULT_DT

        if args.from_legacy:
            if args.scale_unit != "deg":
                raise ValueError("--scale-unit is only valid with JSON input")
            values = np.asarray(parse_legacy_blob(raw, args.legacy_endian))
            gyro_bias = _vector("gyro_bias", values[0:3], BIAS_LIMIT)
            scale = _vector("gyro_scale", values[3:6], SCALE_LIMIT,
                            positive=True)
            gyro_matrix = _gyro_matrix_from_scale(np.radians(scale), np.eye(3))
        elif raw[:4] == MAGIC:
            if args.scale_unit != "deg":
                raise ValueError("--scale-unit is only valid with JSON input")
            bias_q16, scale_q16 = parse_v1_blob(raw)
            gyro_bias = _vector("gyro_bias", [from_q16(v) for v in bias_q16],
                                BIAS_LIMIT)
            scale = _vector("gyro_scale", [from_q16(v) for v in scale_q16],
                            SCALE_LIMIT, positive=True)
            gyro_matrix = _gyro_matrix_from_scale(np.radians(scale), np.eye(3))
        else:
            values = load_json_data(raw)
            gyro_bias = values["gyro_bias"]
            sample_dt = values["dt"]

            if values["accel_matrix"] is not None:
                rotation, accel_matrix = _reconstruct(values["accel_matrix"])
                accel_bias = values["accel_bias"]
                if values["gyro_matrix"] is not None:
                    _, gyro_matrix = _reconstruct(values["gyro_matrix"])
                else:
                    scale = values["gyro_scale"]
                    if args.scale_unit == "deg":
                        scale = np.radians(scale)
                    gyro_matrix = _gyro_matrix_from_scale(scale, rotation)
                    print("note: gyro remap assumed equal to the accel remap",
                          file=sys.stderr)
            else:
                if values["gyro_matrix"] is not None:
                    _, gyro_matrix = _reconstruct(values["gyro_matrix"])
                else:
                    scale = values["gyro_scale"]
                    if args.scale_unit == "deg":
                        scale = np.radians(scale)
                    gyro_matrix = _gyro_matrix_from_scale(scale, np.eye(3))

        if not np.any(gyro_bias):
            print("warning: gyro_bias is all zero; the kernel will not "
                  "auto-estimate bias when a blob is present", file=sys.stderr)

        blob = build_blob_v2(gyro_bias, gyro_matrix, accel_bias, accel_matrix,
                             sample_dt)

        with open(args.output_file, "wb") as output:
            output.write(blob)

    except (OSError, TypeError, ValueError, np.linalg.LinAlgError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1

    print(f"Saved {BLOB_V2_SIZE}-byte v2 fixed-point calibration to {args.output_file}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
