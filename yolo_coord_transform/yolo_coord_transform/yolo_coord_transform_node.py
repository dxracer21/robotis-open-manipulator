import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from yolo_msgs.msg import DetectionArray
from geometry_msgs.msg import PointStamped
import numpy as np

class YoloCoordTransformNode(Node):
    def __init__(self):
        super().__init__('yolo_coord_transform_node')

        # Declare parameters
        self.declare_parameter('yolo_topic', '/yolo/detections')
        self.declare_parameter('output_topic', '/target_workspace_coord')
        self.declare_parameter('target_class_ids', [40, 41])  # 40: wine glass, 41: cup
        self.declare_parameter('z_offset', 0.18)
        self.declare_parameter('frame_id', 'base_link')
        self.declare_parameter('transform_matrix', [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0])

        # Get parameter values
        self.yolo_topic = self.get_parameter('yolo_topic').value
        self.output_topic = self.get_parameter('output_topic').value
        self.target_class_ids = self.get_parameter('target_class_ids').value
        self.z_offset = self.get_parameter('z_offset').value
        self.frame_id = self.get_parameter('frame_id').value
        matrix_flat = self.get_parameter('transform_matrix').value

        # Convert the flat list to a 3x3 numpy array
        if len(matrix_flat) != 9:
            self.get_logger().error(f"Transform matrix must have exactly 9 elements. Got {len(matrix_flat)}")
            self.transform_matrix = np.eye(3)
        else:
            self.transform_matrix = np.array(matrix_flat).reshape(3, 3)

        self.get_logger().info(f"Target Class IDs: {self.target_class_ids}")
        self.get_logger().info(f"Z Offset: {self.z_offset}")
        self.get_logger().info(f"Transform Matrix:\n{self.transform_matrix}")

        # Publisher for workspace coordinates
        self.coord_pub = self.create_publisher(PointStamped, self.output_topic, 10)

        # Subscriber to YOLO detections
        self.yolo_sub = self.create_subscription(
            DetectionArray,
            self.yolo_topic,
            self.yolo_callback,
            qos_profile_sensor_data
        )

    def yolo_callback(self, msg: DetectionArray):
        for detection in msg.detections:
            # Filter by the target class IDs
            if detection.class_id in self.target_class_ids:
                # Extract pixel coordinates (u, v) from the bounding box center
                u = detection.bbox.center.position.x
                v = detection.bbox.center.position.y

                # Create homogeneous pixel coordinate vector [u, v, 1]^T
                pixel_vector = np.array([u, v, 1.0])

                # Apply perspective transform: [x', y', w']^T = H * [u, v, 1]^T
                transformed_vector = np.dot(self.transform_matrix, pixel_vector)

                # Normalize by the third coordinate (w') to get world x and y
                w_prime = transformed_vector[2]
                if w_prime == 0:
                    self.get_logger().warning("Transform resulted in w=0, cannot normalize. Check your matrix.")
                    continue

                world_x = transformed_vector[0] / w_prime
                world_y = transformed_vector[1] / w_prime

                # Create and publish the PointStamped message
                point_msg = PointStamped()
                point_msg.header.stamp = self.get_clock().now().to_msg()
                point_msg.header.frame_id = self.frame_id
                
                point_msg.point.x = world_x
                point_msg.point.y = world_y
                point_msg.point.z = self.z_offset  # Use the configured z-offset

                self.coord_pub.publish(point_msg)
                self.get_logger().debug(f"Published target coord: x={world_x:.3f}, y={world_y:.3f}, z={self.z_offset:.3f}")
                
                # If we only care about one target per frame, we can break here
                # break

def main(args=None):
    rclpy.init(args=args)
    node = YoloCoordTransformNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
