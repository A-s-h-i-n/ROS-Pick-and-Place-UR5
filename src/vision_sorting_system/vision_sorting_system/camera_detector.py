import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Point
from std_msgs.msg import String
from cv_bridge import CvBridge
import cv2
import numpy as np

from vision_sorting_interfaces.srv import ClassifyObject

class CameraDetector(Node):
    def __init__(self):
        super().__init__('camera_detector')
        self.subscription = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            10)
        self.publisher_ = self.create_publisher(Point, '/detected_object', 10)
        self.class_publisher = self.create_publisher(String, '/detected_class', 10)
        self.classifier_client = self.create_client(ClassifyObject, 'classify_object')
        
        self.bridge = CvBridge()
        self.get_logger().info('Camera Detector Node Started')

    def image_callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:
            self.get_logger().error(f'Could not convert image: {e}')
            return

        # HSV Conversion
        hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)

        # Color Ranges
        colors = {
            'red': [
                (np.array([0, 100, 100]), np.array([10, 255, 255])),
                (np.array([170, 100, 100]), np.array([180, 255, 255]))
            ],
            'green': [
                (np.array([40, 40, 40]), np.array([80, 255, 255]))
            ],
            'blue': [
                (np.array([100, 150, 0]), np.array([140, 255, 255]))
            ]
        }
        
        largest_contour = None
        largest_area = 0
        detected_color = None

        for color_name, ranges in colors.items():
            mask = np.zeros(hsv.shape[:2], dtype="uint8")
            for (lower, upper) in ranges:
                mask += cv2.inRange(hsv, lower, upper)
            
            # Morphological operations
            kernel = np.ones((5, 5), np.uint8)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

            contours, _ = cv2.findContours(mask, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
            
            if contours:
                c = max(contours, key=cv2.contourArea)
                area = cv2.contourArea(c)
                if area > 500 and area > largest_area: # Min area threshold
                    largest_area = area
                    largest_contour = c
                    detected_color = color_name

        if largest_contour is not None:
            c = largest_contour
            # Get bounding box or moments
            M = cv2.moments(c)
            if M['m00'] > 0:
                cx = int(M['m10'] / M['m00'])
                cy = int(M['m01'] / M['m00'])
                
                # Publish the center
                point_msg = Point()
                point_msg.x = float(cx)
                point_msg.y = float(cy)
                point_msg.z = 0.0 
                
                self.publisher_.publish(point_msg)
                
                # Directly publish color as class for this demo
                # This overrides the deep learning classifier call for simplicity and robustness in this specific color-demo
                msg = String()
                msg.data = detected_color
                self.class_publisher.publish(msg)
                self.get_logger().info(f'Detected: {detected_color}')

                # Optional: Still call classifier if needed, but for "Color Sorting" user request, color is key.

    def classify_object(self, crop):
        if not self.classifier_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('Classifier service not available')
            return

        req = ClassifyObject.Request()
        req.image = self.bridge.cv2_to_imgmsg(crop, 'bgr8')
        
        future = self.classifier_client.call_async(req)
        future.add_done_callback(self.classification_response)

    def classification_response(self, future):
        try:
            response = future.result()
            self.get_logger().info(f'Detected Object Class: {response.label} ({response.confidence:.2f})')
            # Here we could publish a custom message with class info, 
            # but for simplicity let's stick to the log or publish to a string topic for the coordinator
            msg = String()
            msg.data = f"{response.label}" # Simplification
            self.class_publisher.publish(msg)
        except Exception as e:
            self.get_logger().error(f'Service call failed: {e}')

def main(args=None):
    rclpy.init(args=args)
    camera_detector = CameraDetector()
    rclpy.spin(camera_detector)
    camera_detector.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
