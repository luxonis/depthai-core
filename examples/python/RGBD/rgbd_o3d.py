import depthai as dai
import sys
import numpy as np

try:
    import open3d as o3d
except ImportError:
    sys.exit(
        "Critical dependency missing: Open3D. Please install it using the command: '{} -m pip install open3d' and then rerun the script.".format(
            sys.executable
        )
    )

isRunning = True


def key_callback(vis, action, mods):
    global isRunning
    if action == 0:
        isRunning = False


# Create pipeline

with dai.Pipeline() as p:
    fps = 30
    # Define sources and outputs
    colorSockets = p.getDefaultDevice().getConnectedCameras(dai.CameraSensorType.COLOR)
    colorSocket = colorSockets[0] if colorSockets else dai.CameraBoardSocket.CAM_A
    color = p.create(dai.node.Camera).build(colorSocket)
    depth = p.create(dai.node.Depth).build(dai.node.Depth.Algorithm.AUTO, fps, (640, 400))

    rgbd = p.create(dai.node.RGBD).build(color, depth, (640, 400), fps)

    pclQueue = rgbd.pcl.createOutputQueue(maxSize=4, blocking=False)

    vis = o3d.visualization.VisualizerWithKeyCallback()
    vis.create_window()
    vis.register_key_action_callback(81, key_callback)
    pcd = o3d.geometry.PointCloud()
    coordinateFrame = o3d.geometry.TriangleMesh.create_coordinate_frame(
        size=1000, origin=[0, 0, 0]
    )
    vis.add_geometry(coordinateFrame)
    first = True

    p.start()
    while p.isRunning() and isRunning:
        try:
            inPointCloud = pclQueue.tryGet()
        except dai.MessageQueue.QueueException:
            break
        if inPointCloud is not None:
            points, colors = inPointCloud.getPointsRGB()
            pcd.points = o3d.utility.Vector3dVector(points.astype(np.float64))
            colors = (colors / 255.0).astype(np.float64)
            pcd.colors = o3d.utility.Vector3dVector(np.delete(colors, 3, 1))
            if first:
                vis.add_geometry(pcd)
                first = False
            else:
                vis.update_geometry(pcd)
        vis.poll_events()
        vis.update_renderer()

    vis.destroy_window()
