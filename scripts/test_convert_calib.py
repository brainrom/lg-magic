#!/usr/bin/env python3

import json
import math
import struct
import tempfile
import unittest
from pathlib import Path

import numpy as np

import convert_calib as cc


def v1_blob(gyro_bias, gyro_scale):
    values = [cc.to_q16(value) for value in gyro_bias + gyro_scale]
    values += [0, 0]
    return struct.pack("<4sHH8i", b"LGC2", cc.VERSION, cc.BLOB_SIZE, *values)


class BlobFormatTests(unittest.TestCase):
    def test_blob_v2_size_and_layout(self):
        self.assertEqual(cc.BLOB_V2_SIZE, 108)
        self.assertEqual(cc.BLOB_V2_STRUCT.format, "<4sHH25i")

    def test_blob_v2_header(self):
        blob = cc.build_blob_v2([0, 0, 0],
                                np.eye(3) * 0.001,
                                [0, 0, 0],
                                np.diag([0.3, 0.3, 0.2]))
        self.assertEqual(blob[:4], b"LGC3")
        self.assertEqual(struct.unpack_from("<I", blob)[0], 0x3343474C)
        self.assertEqual(struct.unpack_from("<H", blob, 4)[0], cc.VERSION_V2)
        self.assertEqual(struct.unpack_from("<H", blob, 6)[0], cc.BLOB_V2_SIZE)

    def test_blob_v2_roundtrip(self):
        gyro_bias = [1.5, -2.25, 3.0]
        gyro_matrix = [0.001, 0, 0, 0, 0.002, 0, 0, 0, 0.003]
        accel_bias = [2.0, 3.0, 1.0]
        accel_matrix = [0.296441, 0, 0, 0, 0.290994, 0, 0, 0, 0.227521]
        parsed = cc.parse_blob_v2(cc.build_blob_v2(
            gyro_bias, gyro_matrix, accel_bias, accel_matrix,
            sample_dt=0.02))

        self.assertEqual(parsed["gyro_bias"],
                         [cc.to_q16(v) for v in gyro_bias])
        self.assertEqual(parsed["gyro_matrix"],
                         [cc.to_q16(v) for v in gyro_matrix])
        self.assertEqual(parsed["accel_bias"],
                         [cc.to_q16(v) for v in accel_bias])
        self.assertEqual(parsed["accel_matrix"],
                         [cc.to_q16(v) for v in accel_matrix])
        self.assertEqual(parsed["dt"], cc.to_q16(0.02))

    def test_blob_v2_rejects_bad_header(self):
        blob = bytearray(cc.build_blob_v2(
            [0, 0, 0], np.eye(3) * 0.001, [0, 0, 0], np.diag([0.3, 0.3, 0.2])))
        blob[0] = ord("X")
        with self.assertRaisesRegex(ValueError, "magic"):
            cc.parse_blob_v2(bytes(blob))

        blob = bytearray(cc.build_blob_v2(
            [0, 0, 0], np.eye(3) * 0.001, [0, 0, 0], np.diag([0.3, 0.3, 0.2])))
        struct.pack_into("<H", blob, 6, cc.BLOB_V2_SIZE - 1)
        with self.assertRaisesRegex(ValueError, "size"):
            cc.parse_blob_v2(bytes(blob))

        blob = cc.build_blob_v2(
            [0, 0, 0], np.eye(3) * 0.001, [0, 0, 0], np.diag([0.3, 0.3, 0.2]))
        with self.assertRaisesRegex(ValueError, "too short"):
            cc.parse_blob_v2(blob[:-1])


class ValidationTests(unittest.TestCase):
    def test_rejects_non_finite_values(self):
        for value in (math.nan, math.inf, -math.inf):
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    cc.build_blob_v2([value, 0, 0], np.eye(3), [0, 0, 0], np.eye(3))
                with self.assertRaises(ValueError):
                    cc.build_blob_v2([0, 0, 0],
                                     [[value, 0, 0], [0, 1, 0], [0, 0, 1]],
                                     [0, 0, 0], np.eye(3))
                with self.assertRaises(ValueError):
                    cc.build_blob_v2([0, 0, 0], np.eye(3), [value, 0, 0], np.eye(3))

    def test_rejects_out_of_range_values(self):
        with self.assertRaises(ValueError):
            cc.build_blob_v2([100.001, 0, 0], np.eye(3), [0, 0, 0], np.eye(3))
        with self.assertRaises(ValueError):
            cc.build_blob_v2([0, 0, 0],
                             [[10.001, 0, 0], [0, 1, 0], [0, 0, 1]],
                             [0, 0, 0], np.eye(3))
        with self.assertRaises(ValueError):
            cc.build_blob_v2([0, 0, 0], np.eye(3), [0, 0, 0],
                             [[10.001, 0, 0], [0, 1, 0], [0, 0, 1]])
        with self.assertRaises(ValueError):
            cc.build_blob_v2([0, 0, 0], np.eye(3), [0, 0, 0], np.eye(3),
                             sample_dt=0.2)

    def test_rejects_non_positive_gyro_scale(self):
        for scale in (0.0, -0.001):
            with self.subTest(scale=scale):
                with self.assertRaisesRegex(ValueError, "gyro.scale"):
                    cc._vector("gyro.scale", [scale, 0.07, 0.07],
                               cc.SCALE_LIMIT, positive=True)


class CommandLineV2Tests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.dir = Path(self.tmp.name)

    def _write(self, payload):
        path = self.dir / "calib.json"
        path.write_text(json.dumps(payload), encoding="utf-8")
        return path

    def test_json_with_accel_builds_v2(self):
        json_file = self._write({
            "gyro": {"bias": [1.5, -2.25, 3.0],
                     "scale": [0.061037, 0.061037, 0.061037]},
            "accel": {"bias": [2.0, 3.0, 1.0],
                      "matrix": [[0.296441, 0.0, 0.0],
                                 [0.0, 0.290994, 0.0],
                                 [0.0, 0.0, 0.227521]]},
        })
        out_file = self.dir / "calib.bin"

        self.assertEqual(cc.main([str(json_file), str(out_file)]), 0)
        self.assertEqual(out_file.stat().st_size, cc.BLOB_V2_SIZE)
        parsed = cc.parse_blob_v2(out_file.read_bytes())

        scale = cc.to_q16(math.radians(0.061037))
        self.assertEqual(parsed["gyro_matrix"][0], scale)
        self.assertEqual(parsed["gyro_matrix"][4], scale)
        self.assertEqual(parsed["gyro_matrix"][8], scale)
        self.assertEqual(parsed["gyro_matrix"][1], 0)
        self.assertEqual(parsed["accel_bias"][0], cc.to_q16(2.0))
        self.assertEqual(parsed["accel_matrix"][0], cc.to_q16(0.296441))
        self.assertEqual(parsed["accel_matrix"][4], cc.to_q16(0.290994))
        self.assertEqual(parsed["accel_matrix"][8], cc.to_q16(0.227521))
        self.assertEqual(parsed["dt"], cc.to_q16(cc.DEFAULT_DT))

    def test_json_gyro_remap_follows_accel_remap(self):
        json_file = self._write({
            "gyro": {"bias": [0, 0, 0],
                     "scale": [0.061037, 0.061037, 0.061037]},
            "accel": {"bias": [0, 0, 0],
                      "matrix": [[0.0, -0.290994, 0.0],
                                 [0.296441, 0.0, 0.0],
                                 [0.0, 0.0, 0.227521]]},
        })
        out_file = self.dir / "calib.bin"

        self.assertEqual(cc.main([str(json_file), str(out_file)]), 0)
        parsed = cc.parse_blob_v2(out_file.read_bytes())
        scale = cc.to_q16(math.radians(0.061037))

        # Rz90 * diag(scale): row 0 has -scale in column 1, row 1 has scale in column 0.
        self.assertEqual(parsed["gyro_matrix"][0], 0)
        self.assertEqual(parsed["gyro_matrix"][1], -scale)
        self.assertEqual(parsed["gyro_matrix"][3], scale)
        self.assertEqual(parsed["gyro_matrix"][4], 0)
        self.assertEqual(parsed["gyro_matrix"][8], scale)

    def test_json_with_accel_reflection_is_rejected(self):
        json_file = self._write({
            "gyro": {"bias": [0, 0, 0], "scale": [0.061037] * 3},
            "accel": {"bias": [0, 0, 0],
                      "matrix": [[-0.296441, 0.0, 0.0],
                                 [0.0, 0.290994, 0.0],
                                 [0.0, 0.0, 0.227521]]},
        })
        out_file = self.dir / "calib.bin"

        self.assertEqual(cc.main([str(json_file), str(out_file)]), 1)
        self.assertFalse(out_file.exists())

    def test_json_without_accel_builds_v2_without_accel(self):
        for accel in (None, {}, {"bias": [], "matrix": []}):
            with self.subTest(accel=accel):
                payload = {
                    "gyro": {"bias": [1.5, 0, 0],
                             "scale": [0.07, 0.07, 0.07]}
                }
                if accel is not None:
                    payload["accel"] = accel
                json_file = self._write(payload)
                out_file = self.dir / "calib.bin"

                self.assertEqual(cc.main([str(json_file), str(out_file)]), 0)
                self.assertEqual(out_file.stat().st_size, cc.BLOB_V2_SIZE)
                parsed = cc.parse_blob_v2(out_file.read_bytes())
                self.assertEqual(parsed["gyro_bias"][0], cc.to_q16(1.5))
                self.assertEqual(parsed["accel_matrix"], [0] * 9)

    def test_json_report_period(self):
        json_file = self._write({
            "dt": 0.02,
            "gyro": {"bias": [0, 0, 0], "scale": [0.07, 0.07, 0.07]},
        })
        out_file = self.dir / "calib.bin"

        self.assertEqual(cc.main([str(json_file), str(out_file)]), 0)
        parsed = cc.parse_blob_v2(out_file.read_bytes())
        self.assertEqual(parsed["dt"], cc.to_q16(0.02))

    def test_json_rejects_invalid_report_period(self):
        json_file = self._write({
            "dt": 0.2,
            "gyro": {"bias": [0, 0, 0], "scale": [0.07, 0.07, 0.07]},
        })
        out_file = self.dir / "calib.bin"

        self.assertEqual(cc.main([str(json_file), str(out_file)]), 1)
        self.assertFalse(out_file.exists())

    def test_json_scale_unit_rad(self):
        json_file = self._write({
            "gyro": {"bias": [1.5, 0, 0],
                     "scale": [0.001, 0.002, 0.003]}
        })
        out_file = self.dir / "calib.bin"

        self.assertEqual(cc.main([str(json_file), str(out_file),
                                  "--scale-unit", "rad"]), 0)
        parsed = cc.parse_blob_v2(out_file.read_bytes())
        for index, value in enumerate((0.001, 0.002, 0.003)):
            self.assertEqual(parsed["gyro_matrix"][4 * index],
                             cc.to_q16(value))

    def test_json_missing_gyro_section(self):
        json_file = self._write({"accel": {}})
        out_file = self.dir / "calib.bin"

        self.assertEqual(cc.main([str(json_file), str(out_file)]), 1)
        self.assertFalse(out_file.exists())


class LegacyTests(unittest.TestCase):
    def test_parse_legacy_little_and_big_endian(self):
        values = (1.5, -2.25, 3.0, 0.07, 0.08, 0.09, 0.2, 0.5)
        little = struct.pack("<3f3fff", *values)
        big = struct.pack(">3f3fff", *values)

        for parsed, expected in ((cc.parse_legacy_blob(little, "little"), values),
                                 (cc.parse_legacy_blob(big, "big"), values)):
            for got, want in zip(parsed, expected):
                self.assertAlmostEqual(got, want)
        self.assertNotEqual(cc.parse_legacy_blob(big, "little")[0], values[0])

    def test_v1_blob_upgrade(self):
        blob = v1_blob([1.5, -2.25, 3.0], [0.07, 0.08, 0.09])
        bias, scale = cc.parse_v1_blob(blob)

        self.assertEqual(bias, [cc.to_q16(v) for v in (1.5, -2.25, 3.0)])
        self.assertEqual(scale, [cc.to_q16(v) for v in (0.07, 0.08, 0.09)])


class CommandLineUpgradeTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.dir = Path(self.tmp.name)

    def test_v1_blob_upgrade(self):
        input_file = self.dir / "v1.bin"
        out_file = self.dir / "calib.bin"
        input_file.write_bytes(v1_blob([1.5, -2.25, 3.0],
                                       [0.07, 0.08, 0.09]))

        self.assertEqual(cc.main([str(input_file), str(out_file)]), 0)
        self.assertEqual(out_file.stat().st_size, cc.BLOB_V2_SIZE)
        parsed = cc.parse_blob_v2(out_file.read_bytes())
        self.assertEqual(parsed["gyro_bias"][1], cc.to_q16(-2.25))
        self.assertEqual(parsed["gyro_matrix"][4],
                         cc.to_q16(math.radians(0.08)))
        self.assertEqual(parsed["accel_matrix"], [0] * 9)
        self.assertEqual(parsed["dt"], cc.to_q16(cc.DEFAULT_DT))

    def test_legacy_input(self):
        input_file = self.dir / "legacy.bin"
        out_file = self.dir / "calib.bin"
        input_file.write_bytes(struct.pack(
            "<3f3fff", 1.5, -2.25, 3.0, 0.07, 0.08, 0.09, 0.2, 0.5))

        self.assertEqual(cc.main([str(input_file), str(out_file),
                                  "--from-legacy"]), 0)
        parsed = cc.parse_blob_v2(out_file.read_bytes())
        self.assertEqual(parsed["gyro_bias"][1], cc.to_q16(-2.25))
        self.assertEqual(parsed["gyro_matrix"][4],
                         cc.to_q16(math.radians(0.08)))
        self.assertEqual(parsed["accel_matrix"], [0] * 9)
        self.assertEqual(parsed["dt"], cc.to_q16(cc.DEFAULT_DT))

    def test_legacy_big_endian_input(self):
        input_file = self.dir / "legacy-be.bin"
        out_file = self.dir / "calib.bin"
        input_file.write_bytes(struct.pack(
            ">3f3fff", 1.5, -2.25, 3.0, 0.07, 0.08, 0.09, 0.2, 0.5))

        self.assertEqual(cc.main([str(input_file), str(out_file),
                                  "--from-legacy", "--legacy-endian", "big"]), 0)
        parsed = cc.parse_blob_v2(out_file.read_bytes())
        self.assertEqual(parsed["gyro_bias"][0], cc.to_q16(1.5))

    def test_scale_unit_rejected_for_legacy(self):
        input_file = self.dir / "legacy.bin"
        out_file = self.dir / "calib.bin"
        input_file.write_bytes(struct.pack(
            "<3f3fff", 1, 0, 0, 0.07, 0.07, 0.07, 0.2, 0.5))

        self.assertEqual(cc.main([str(input_file), str(out_file),
                                  "--from-legacy", "--scale-unit", "rad"]), 1)
        self.assertFalse(out_file.exists())


if __name__ == "__main__":
    unittest.main()
