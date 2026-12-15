"""Hardware-free checks of the distortion refinement Python API."""
import unittest

import depthai as dai


def make_refinement(dx=0.0):
    refinement = dai.DistortionRefinement()
    refinement.nx = refinement.ny = 4
    refinement.gridBounds = [-0.8, -0.6, 0.8, 0.6]
    refinement.controlPoints = [dx, -dx] * 16
    return refinement


def opencv_fields(handler):
    data = handler.eepromToJson()
    data.pop('distortionRefinements', None)
    data['cameraData'] = sorted(data['cameraData'], key=lambda camera: camera[0])
    return data


class DistortionRefinementTests(unittest.TestCase):
    def test_set_roundtrip_and_clear_preserve_opencv(self):
        handler = dai.CalibrationHandler()
        before = opencv_fields(handler)
        handler.setDistortionRefinement(dai.CameraBoardSocket.CAM_B, make_refinement(0.001))
        self.assertEqual(opencv_fields(handler), before)
        restored = dai.CalibrationHandler.fromJson(handler.eepromToJson())
        refinement = restored.getDistortionRefinement(dai.CameraBoardSocket.CAM_B)
        self.assertEqual(list(refinement.gridBounds), [-0.8, -0.6, 0.8, 0.6])
        self.assertEqual(list(refinement.controlPoints), [0.001, -0.001] * 16)
        self.assertIsNone(restored.getDistortionRefinement(dai.CameraBoardSocket.CAM_C))
        restored.clearDistortionRefinement(dai.CameraBoardSocket.CAM_B)
        self.assertIsNone(restored.getDistortionRefinement(dai.CameraBoardSocket.CAM_B))
        self.assertEqual(opencv_fields(restored), before)

    def test_refinement_moves_pixels_in_any_scaled_image(self):
        # A constant control grid is a constant shift of dx in normalized coordinates, so fx * dx in pixels
        refinement = make_refinement(0.001)
        native = dai.utility.applyDistortionRefinement([[320.0, 240.0], [100.0, 50.0]], [[400, 0, 320], [0, 410, 240], [0, 0, 1]], refinement)
        self.assertAlmostEqual(native[0][0], 320 + 400 * 0.001, places=9)
        self.assertAlmostEqual(native[1][1], 50 - 410 * 0.001, places=9)
        half = dai.utility.applyDistortionRefinement([[50.0, 25.0]], [[200, 0, 160], [0, 205, 120], [0, 0, 1]], refinement)
        self.assertAlmostEqual(half[0][0], native[1][0] / 2, places=9)
        self.assertAlmostEqual(half[0][1], native[1][1] / 2, places=9)

    def test_invalid_refinement_is_rejected(self):
        refinement = make_refinement()
        refinement.controlPoints = refinement.controlPoints[:-1]
        with self.assertRaises(ValueError):
            dai.CalibrationHandler().setDistortionRefinement(dai.CameraBoardSocket.CAM_B, refinement)


    def test_pipeline_switch_is_off_by_default(self):
        pipeline = dai.Pipeline(False)
        self.assertFalse(pipeline.isDistortionRefinementEnabled())
        pipeline.enableDistortionRefinement()
        self.assertTrue(pipeline.getGlobalProperties().distortionRefinement)
        pipeline.enableDistortionRefinement(False)
        self.assertFalse(pipeline.isDistortionRefinementEnabled())


if __name__ == '__main__':
    unittest.main()
