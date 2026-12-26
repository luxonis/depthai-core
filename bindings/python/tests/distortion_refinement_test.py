"""Hardware-free checks of the distortion refinement Python API."""
import unittest

import depthai as dai


def make_refinement(dx=0.0):
    refinement = dai.DistortionRefinement()
    refinement.nx = refinement.ny = 4
    refinement.gridBounds = [-0.8, -0.6, 0.8, 0.6]
    refinement.coefficients = [dx, -dx] * 16
    return refinement


def opencv_fields(handler):
    data = handler.eepromToJson()
    data.pop('distortionRefinements', None)
    data['cameraData'] = sorted(data['cameraData'], key=lambda camera: camera[0])
    return data


def make_camera_handler():
    handler = dai.CalibrationHandler()
    intrinsics = [[800.0, 0.0, 640.0], [0.0, 800.0, 400.0], [0.0, 0.0, 1.0]]
    handler.setCameraIntrinsics(dai.CameraBoardSocket.CAM_B, intrinsics, 1280, 800)
    handler.setDistortionCoefficients(dai.CameraBoardSocket.CAM_B, [0.1, -0.2, 0.001, -0.002])
    handler.setCameraType(dai.CameraBoardSocket.CAM_B, dai.CameraModel.Perspective)
    return handler, intrinsics


class DistortionRefinementTests(unittest.TestCase):
    def test_set_roundtrip_and_clear_preserve_opencv(self):
        handler, _ = make_camera_handler()
        before = opencv_fields(handler)
        handler.setDistortionRefinement(dai.CameraBoardSocket.CAM_B, make_refinement(0.001))
        self.assertEqual(opencv_fields(handler), before)
        restored = dai.CalibrationHandler.fromJson(handler.eepromToJson())
        refinement = restored.getDistortionRefinement(dai.CameraBoardSocket.CAM_B)
        self.assertEqual(list(refinement.gridBounds), [-0.8, -0.6, 0.8, 0.6])
        self.assertEqual(list(refinement.coefficients), [0.001, -0.001] * 16)
        self.assertIsNone(restored.getDistortionRefinement(dai.CameraBoardSocket.CAM_C))
        restored.clearDistortionRefinement(dai.CameraBoardSocket.CAM_B)
        self.assertIsNone(restored.getDistortionRefinement(dai.CameraBoardSocket.CAM_B))
        self.assertEqual(opencv_fields(restored), before)

    def test_changing_opencv_model_clears_stale_refinement(self):
        handler, intrinsics = make_camera_handler()
        handler.setDistortionRefinement(dai.CameraBoardSocket.CAM_B, make_refinement(0.001))
        handler.setDistortionRefinement(dai.CameraBoardSocket.CAM_C, make_refinement(0.002))

        # Identical values keep the refinement
        handler.setCameraIntrinsics(dai.CameraBoardSocket.CAM_B, intrinsics, 1280, 800)
        handler.setDistortionCoefficients(dai.CameraBoardSocket.CAM_B, [0.1, -0.2, 0.001, -0.002])
        handler.setCameraType(dai.CameraBoardSocket.CAM_B, dai.CameraModel.Perspective)
        self.assertIsNotNone(handler.getDistortionRefinement(dai.CameraBoardSocket.CAM_B))

        # Changing intrinsics clears CAM_B only
        changed_k = [[810.0, 0.0, 640.0], [0.0, 800.0, 400.0], [0.0, 0.0, 1.0]]
        handler.setCameraIntrinsics(dai.CameraBoardSocket.CAM_B, changed_k, 1280, 800)
        self.assertIsNone(handler.getDistortionRefinement(dai.CameraBoardSocket.CAM_B))
        self.assertIsNotNone(handler.getDistortionRefinement(dai.CameraBoardSocket.CAM_C))

        # Changing distortion coefficients clears CAM_B
        handler.setDistortionRefinement(dai.CameraBoardSocket.CAM_B, make_refinement(0.001))
        handler.setDistortionCoefficients(dai.CameraBoardSocket.CAM_B, [0.15, -0.2, 0.001, -0.002])
        self.assertIsNone(handler.getDistortionRefinement(dai.CameraBoardSocket.CAM_B))

        # Changing camera type clears CAM_B
        handler.setDistortionRefinement(dai.CameraBoardSocket.CAM_B, make_refinement(0.001))
        handler.setCameraType(dai.CameraBoardSocket.CAM_B, dai.CameraModel.Fisheye)
        self.assertIsNone(handler.getDistortionRefinement(dai.CameraBoardSocket.CAM_B))

    def test_invalid_refinement_is_rejected(self):
        refinement = make_refinement()
        refinement.coefficients = refinement.coefficients[:-1]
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
