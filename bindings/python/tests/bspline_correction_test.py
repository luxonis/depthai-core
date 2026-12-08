"""Hardware-free checks of the B-spline correction Python API."""
import unittest

import depthai as dai


def make_correction(dx=0.0):
    correction = dai.BsplineCorrection()
    correction.nx = correction.ny = 4
    correction.gridBounds = [-0.8, -0.6, 0.8, 0.6]
    correction.controlPoints = [dx, -dx] * 16
    return correction


def opencv_fields(handler):
    data = handler.eepromToJson()
    data.pop('bsplineCorrections', None)
    data['cameraData'] = sorted(data['cameraData'], key=lambda camera: camera[0])
    return data


class BsplineCorrectionTests(unittest.TestCase):
    def test_set_roundtrip_and_clear_preserve_opencv(self):
        handler = dai.CalibrationHandler()
        before = opencv_fields(handler)
        handler.setBsplineCorrection(dai.CameraBoardSocket.CAM_B, make_correction(0.001))
        self.assertEqual(opencv_fields(handler), before)
        restored = dai.CalibrationHandler.fromJson(handler.eepromToJson())
        correction = restored.getBsplineCorrection(dai.CameraBoardSocket.CAM_B)
        self.assertEqual(list(correction.gridBounds), [-0.8, -0.6, 0.8, 0.6])
        self.assertEqual(list(correction.controlPoints), [0.001, -0.001] * 16)
        self.assertIsNone(restored.getBsplineCorrection(dai.CameraBoardSocket.CAM_C))
        restored.clearBsplineCorrection(dai.CameraBoardSocket.CAM_B)
        self.assertIsNone(restored.getBsplineCorrection(dai.CameraBoardSocket.CAM_B))
        self.assertEqual(opencv_fields(restored), before)

    def test_correction_moves_pixels_in_any_scaled_image(self):
        # A constant control grid is a constant shift of dx in normalized coordinates, so fx * dx in pixels
        correction = make_correction(0.001)
        native = dai.utility.correctPointsBspline([[320.0, 240.0], [100.0, 50.0]], [[400, 0, 320], [0, 410, 240], [0, 0, 1]], correction)
        self.assertAlmostEqual(native[0][0], 320 + 400 * 0.001, places=9)
        self.assertAlmostEqual(native[1][1], 50 - 410 * 0.001, places=9)
        half = dai.utility.correctPointsBspline([[50.0, 25.0]], [[200, 0, 160], [0, 205, 120], [0, 0, 1]], correction)
        self.assertAlmostEqual(half[0][0], native[1][0] / 2, places=9)
        self.assertAlmostEqual(half[0][1], native[1][1] / 2, places=9)

    def test_invalid_correction_is_rejected(self):
        correction = make_correction()
        correction.controlPoints = correction.controlPoints[:-1]
        with self.assertRaises(ValueError):
            dai.CalibrationHandler().setBsplineCorrection(dai.CameraBoardSocket.CAM_B, correction)


    def test_pipeline_switch_is_off_by_default(self):
        pipeline = dai.Pipeline(False)
        self.assertFalse(pipeline.isBsplineCorrectionEnabled())
        pipeline.enableBsplineCorrection()
        self.assertTrue(pipeline.getGlobalProperties().bsplineCorrection)
        pipeline.enableBsplineCorrection(False)
        self.assertFalse(pipeline.isBsplineCorrectionEnabled())


if __name__ == '__main__':
    unittest.main()
