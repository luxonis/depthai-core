"""Hardware-free checks of the B-spline lens model Python API."""
import unittest

import depthai as dai


def make_lens(correction=0.0):
    lens = dai.BsplineCameraCalibration()
    lens.width, lens.height = 640, 480
    lens.nx = lens.ny = 4
    lens.fovXDegrees = 80
    lens.intrinsics = [400, 410, 320, 240]
    lens.controlPoints = [correction, -correction] * 16
    return lens


def legacy_fields(handler):
    data = handler.eepromToJson()
    data.pop('bsplineCameraData', None)
    data['cameraData'] = sorted(data['cameraData'], key=lambda camera: camera[0])
    return data


class BsplineCalibrationTests(unittest.TestCase):
    def test_set_roundtrip_and_clear_preserve_legacy(self):
        handler = dai.CalibrationHandler()
        before = legacy_fields(handler)
        handler.setBsplineCameraCalibration(dai.CameraBoardSocket.CAM_B, make_lens(0.001))
        self.assertEqual(legacy_fields(handler), before)
        restored = dai.CalibrationHandler.fromJson(handler.eepromToJson())
        lens = restored.getBsplineCameraCalibration(dai.CameraBoardSocket.CAM_B)
        self.assertEqual(lens.width, 640)
        self.assertEqual(list(lens.intrinsics), [400, 410, 320, 240])
        self.assertEqual(list(lens.controlPoints), [0.001, -0.001] * 16)
        self.assertIsNone(restored.getBsplineCameraCalibration(dai.CameraBoardSocket.CAM_C))
        restored.clearBsplineCameraCalibration(dai.CameraBoardSocket.CAM_B)
        self.assertIsNone(restored.getBsplineCameraCalibration(dai.CameraBoardSocket.CAM_B))
        self.assertEqual(legacy_fields(restored), before)

    def test_resize_and_crop(self):
        handler = dai.CalibrationHandler()
        handler.setCameraIntrinsics(dai.CameraBoardSocket.CAM_B, [[400, 0, 320], [0, 410, 240], [0, 0, 1]], 640, 480)
        handler.setBsplineCameraCalibration(dai.CameraBoardSocket.CAM_B, make_lens())
        lens = handler.getBsplineCameraCalibration(dai.CameraBoardSocket.CAM_B, 320, 240, dai.Point2f(10, 20), dai.Point2f(320, 240), False)
        self.assertEqual((lens.width, lens.height), (310, 220))
        self.assertEqual(list(lens.intrinsics), [200, 205, 150, 100])
        frame_lens = handler.getBsplineCameraCalibration(dai.CameraBoardSocket.CAM_B, [[200, 0, 150], [0, 205, 100], [0, 0, 1]], 310, 220)
        self.assertEqual((frame_lens.width, frame_lens.height), (310, 220))
        self.assertEqual(list(frame_lens.intrinsics), [200, 205, 150, 100])

    def test_project_and_unproject(self):
        lens = make_lens(0.001)
        params = (list(lens.intrinsics), list(lens.controlPoints), lens.nx, lens.ny, lens.fovXDegrees)
        pixels = dai.utility.projectPointsBspline([[0.0, 0.0, 1.0], [0.1, -0.2, 1.0]], *params)
        self.assertAlmostEqual(pixels[0][0], 320 + 400 * 0.001, places=9)
        rays = dai.utility.unprojectPointsBspline(pixels, *params)
        norm = (0.1 ** 2 + 0.2 ** 2 + 1) ** 0.5
        for value, expected in zip(rays[1], [0.1 / norm, -0.2 / norm, 1 / norm]):
            self.assertAlmostEqual(value, expected, places=6)

    def test_set_from_parameters(self):
        handler = dai.CalibrationHandler()
        handler.setBsplineCameraCalibration(dai.CameraBoardSocket.CAM_C, [400, 410, 320, 240], [0.002, -0.002] * 16, 4, 4, 80, 640, 480)
        expected = dai.CalibrationHandler()
        expected.setBsplineCameraCalibration(dai.CameraBoardSocket.CAM_C, make_lens(0.002))
        self.assertEqual(handler.eepromToJson(), expected.eepromToJson())

    def test_invalid_lens_is_rejected(self):
        lens = make_lens()
        lens.controlPoints = lens.controlPoints[:-1]
        with self.assertRaises(ValueError):
            dai.CalibrationHandler().setBsplineCameraCalibration(dai.CameraBoardSocket.CAM_B, lens)

    def test_opencv_is_the_default(self):
        models = dai.node.StereoDepth.RectificationModel
        self.assertEqual(dai.StereoDepthProperties().rectificationModel, models.OPENCV)
        self.assertNotEqual(models.BSPLINE, models.OPENCV)
        self.assertIs(models, dai.RectificationModel)
        self.assertIs(dai.node.Rectification.RectificationModel, dai.RectificationModel)
        self.assertEqual(dai.RectificationProperties().rectificationModel, models.OPENCV)


if __name__ == '__main__':
    unittest.main()
