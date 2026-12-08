"""Hardware-free checks of the B-spline correction Python API."""
import unittest

import depthai as dai


def make_correction(dx=0.0):
    correction = dai.BsplineCameraCalibration()
    correction.width, correction.height = 640, 480
    correction.nx = correction.ny = 4
    correction.gridBounds = [-0.8, -0.6, 0.8, 0.6]
    correction.controlPoints = [dx, -dx] * 16
    return correction


def opencv_fields(handler):
    data = handler.eepromToJson()
    data.pop('bsplineCameraData', None)
    data['cameraData'] = sorted(data['cameraData'], key=lambda camera: camera[0])
    return data


class BsplineCalibrationTests(unittest.TestCase):
    def test_set_roundtrip_and_clear_preserve_opencv(self):
        handler = dai.CalibrationHandler()
        before = opencv_fields(handler)
        handler.setBsplineCameraCalibration(dai.CameraBoardSocket.CAM_B, make_correction(0.001))
        self.assertEqual(opencv_fields(handler), before)
        restored = dai.CalibrationHandler.fromJson(handler.eepromToJson())
        correction = restored.getBsplineCameraCalibration(dai.CameraBoardSocket.CAM_B)
        self.assertEqual(correction.width, 640)
        self.assertEqual(list(correction.gridBounds), [-0.8, -0.6, 0.8, 0.6])
        self.assertEqual(list(correction.controlPoints), [0.001, -0.001] * 16)
        self.assertIsNone(restored.getBsplineCameraCalibration(dai.CameraBoardSocket.CAM_C))
        restored.clearBsplineCameraCalibration(dai.CameraBoardSocket.CAM_B)
        self.assertIsNone(restored.getBsplineCameraCalibration(dai.CameraBoardSocket.CAM_B))
        self.assertEqual(opencv_fields(restored), before)

    def test_correction_moves_pixels_in_any_scaled_image(self):
        # A constant control grid is a constant shift of dx in normalized coordinates, so fx * dx in pixels
        correction = make_correction(0.001)
        native = dai.utility.correctPointsBspline([[320.0, 240.0], [100.0, 50.0]], [400, 410, 320, 240], correction)
        self.assertAlmostEqual(native[0][0], 320 + 400 * 0.001, places=9)
        self.assertAlmostEqual(native[1][1], 50 - 410 * 0.001, places=9)
        half = dai.utility.correctPointsBspline([[50.0, 25.0]], [200, 205, 160, 120], correction)
        self.assertAlmostEqual(half[0][0], native[1][0] / 2, places=9)
        self.assertAlmostEqual(half[0][1], native[1][1] / 2, places=9)

    def test_set_from_parameters(self):
        handler = dai.CalibrationHandler()
        handler.setBsplineCameraCalibration(dai.CameraBoardSocket.CAM_C, [-0.8, -0.6, 0.8, 0.6], [0.002, -0.002] * 16, 4, 4, 640, 480)
        expected = dai.CalibrationHandler()
        expected.setBsplineCameraCalibration(dai.CameraBoardSocket.CAM_C, make_correction(0.002))
        self.assertEqual(handler.eepromToJson(), expected.eepromToJson())

    def test_invalid_correction_is_rejected(self):
        correction = make_correction()
        correction.controlPoints = correction.controlPoints[:-1]
        with self.assertRaises(ValueError):
            dai.CalibrationHandler().setBsplineCameraCalibration(dai.CameraBoardSocket.CAM_B, correction)

    def test_opencv_is_the_default(self):
        models = dai.node.StereoDepth.RectificationModel
        self.assertEqual(dai.StereoDepthProperties().rectificationModel, models.OPENCV)
        self.assertNotEqual(models.BSPLINE, models.OPENCV)
        self.assertIs(models, dai.RectificationModel)
        self.assertIs(dai.node.Rectification.RectificationModel, dai.RectificationModel)
        self.assertEqual(dai.RectificationProperties().rectificationModel, models.OPENCV)


if __name__ == '__main__':
    unittest.main()
