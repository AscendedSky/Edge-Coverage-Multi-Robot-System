#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.srv import SetCameraInfo
from sensor_msgs.msg import CameraInfo

def main():
    rclpy.init()
    node = Node('set_camera_info_client')
    client = node.create_client(SetCameraInfo, '/camera/set_camera_info')

    if not client.wait_for_service(timeout_sec=5.0):
        node.get_logger().error('Service /camera/set_camera_info not available')
        return

    # Create the CameraInfo message
    ci = CameraInfo()
    ci.width = 320
    ci.height = 240
    ci.distortion_model = 'equidistant'
    ci.d = [-0.025484, 0.762673, -1.128748, 0.355396]
    ci.k = [103.96865, -0.06106, 159.15198,
            0.0,        105.43354, 119.49596,
            0.0,        0.0,        1.0]
    ci.r = [1.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            0.0, 0.0, 1.0]
    ci.p = [103.96865, -0.06106, 159.15198, 0.0,
            0.0,        105.43354, 119.49596, 0.0,
            0.0,        0.0,         1.0,         0.0]
    ci.header.frame_id = 'camera'  # adjust if necessary

    req = SetCameraInfo.Request()
    req.camera_info = ci

    future = client.call_async(req)
    rclpy.spin_until_future_complete(node, future)

    if future.result() is not None:
        response = future.result()
        node.get_logger().info(f"Service response: success={response.success}, message='{response.status_message}'")
    else:
        node.get_logger().error("Service call failed")

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
