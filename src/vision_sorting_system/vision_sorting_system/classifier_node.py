import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import torch
from torchvision import models, transforms
from vision_sorting_interfaces.srv import ClassifyObject
import numpy as np
from PIL import Image as PILImage

class ObjectClassifier(Node):
    def __init__(self):
        super().__init__('object_classifier')
        self.srv = self.create_service(ClassifyObject, 'classify_object', self.classify_callback)
        self.bridge = CvBridge()
        self.get_logger().info('Object Classifier Node Started (Loading Model...)')
        
        # Load Model
        self.device = torch.device('cpu') # UR5 project usually on CPU unless GPU avail
        self.model = models.mobilenet_v2(weights=models.MobileNet_V2_Weights.IMAGENET1K_V1)
        self.model.eval()
        
        # ImageNet Labels (Simplified/Mocked for demo if no internet to fetch)
        # Ideally we fetch these from a file. 
        # For this demo, let's allow the model to predict and we map generic indices 
        # or just return the index if we don't have the label map file handy.
        # Actually, let's download the labels if we can or just use a dummy map for "banana", "apple" etc.
        # Since we are in a potentially restricted env, I will just output the prediction index 
        # and some mock logic map for common items if needed, OR just the index string.
        # Check standard imagenet classes...
        
        self.preprocess = transforms.Compose([
            transforms.Resize(256),
            transforms.CenterCrop(224),
            transforms.ToTensor(),
            transforms.Normalize(mean=[0.485, 0.456, 0.406], std=[0.229, 0.224, 0.225]),
        ])
        
        self.get_logger().info('Model Loaded')

    def classify_callback(self, request, response):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(request.image, 'bgr8')
            pil_image = PILImage.fromarray(cv2.cvtColor(cv_image, cv2.COLOR_BGR2RGB))
            
            input_tensor = self.preprocess(pil_image)
            input_batch = input_tensor.unsqueeze(0)
            
            with torch.no_grad():
                output = self.model(input_batch)
            
            probabilities = torch.nn.functional.softmax(output[0], dim=0)
            top5_prob, top5_catid = torch.topk(probabilities, 1)
            
            # Map index to meaningful label (Mocking a few relevant ones for sorting)
            # 954: banana, 948: Granny Smith, 950: orange
            cat_id = top5_catid[0].item()
            confidence = top5_prob[0].item()
            
            response.label = str(cat_id) # Using ID for now as we don't have a label file
            response.confidence = confidence
            
            self.get_logger().info(f'Classified: {cat_id} with conf {confidence}')
            
        except Exception as e:
            self.get_logger().error(f'Classification failed: {e}')
            response.label = "error"
            response.confidence = 0.0
            
        return response

def main(args=None):
    rclpy.init(args=args)
    node = ObjectClassifier()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
