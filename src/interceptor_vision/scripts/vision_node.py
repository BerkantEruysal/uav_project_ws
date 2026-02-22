#!/usr/bin/env python3
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import PointStamped

def imgmsg_to_cv2(msg):
    dtype = np.uint8
    if msg.encoding == "bgr8":
        num_channels = 3
        img = np.frombuffer(msg.data, dtype=dtype).reshape(msg.height, msg.width, num_channels)
        return img
    elif msg.encoding == "rgb8":
        num_channels = 3
        img = np.frombuffer(msg.data, dtype=dtype).reshape(msg.height, msg.width, num_channels)
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    elif msg.encoding == "mono8":
        img = np.frombuffer(msg.data, dtype=dtype).reshape(msg.height, msg.width)
        return img
    else:
        raise ValueError(f"Unsupported encoding: {msg.encoding}")

class YoloDetector:
    def __init__(self, model_path, conf_threshold, nms_threshold, input_size):
        self.conf_threshold = conf_threshold
        self.nms_threshold = nms_threshold
        self.input_size = input_size
        self.net = None
        if model_path:
            self.net = cv2.dnn.readNetFromONNX(model_path)
            
    def format_to_square(self, source):
        col, row = source.shape[1], source.shape[0]
        _max = max(col, row)
        result = np.zeros((_max, _max, 3), np.uint8)
        result[0:row, 0:col] = source
        return result

    def detect(self, frame):
        if self.net is None or frame is None:
            return []
            
        input_image = self.format_to_square(frame)
        blob = cv2.dnn.blobFromImage(input_image, 1.0/255.0, (self.input_size, self.input_size), swapRB=True)
        self.net.setInput(blob)
        preds = self.net.forward(self.net.getUnconnectedOutLayersNames())
        
        # YOLOv8 format: preds[0] shape is (1, 4 + classes, predictions)
        outputs = preds[0][0] # shape (4+classes, 8400)
        outputs = outputs.T # shape (8400, 4+classes)
        
        x_factor = input_image.shape[1] / self.input_size
        y_factor = input_image.shape[0] / self.input_size
        
        class_ids = []
        confidences = []
        boxes = []
        
        for r in range(outputs.shape[0]):
            row = outputs[r]
            classes_scores = row[4:]
            _, max_score, _, max_class_loc = cv2.minMaxLoc(classes_scores)
            
            if max_score > self.conf_threshold:
                confidences.append(float(max_score))
                class_ids.append(max_class_loc[1])
                
                x, y, w, h = row[0].item(), row[1].item(), row[2].item(), row[3].item()
                left = int((x - 0.5 * w) * x_factor)
                top = int((y - 0.5 * h) * y_factor)
                width = int(w * x_factor)
                height = int(h * y_factor)
                boxes.append([left, top, width, height])
                
        indices = cv2.dnn.NMSBoxes(boxes, confidences, self.conf_threshold, self.nms_threshold)
        
        detections = []
        if len(indices) > 0:
            for i in indices.flatten():
                detections.append({
                    "class_id": class_ids[i],
                    "confidence": confidences[i],
                    "bbox": boxes[i]
                })
        return detections

class VisionNode(Node):
    def __init__(self):
        super().__init__('vision_node')
        self.declare_parameter('camera_topic', '/camera/image_raw')
        self.declare_parameter('display_window', True)
        self.declare_parameter('model_path', '')
        self.declare_parameter('confidence_threshold', 0.5)
        self.declare_parameter('nms_threshold', 0.45)
        self.declare_parameter('input_size', 640)
        self.declare_parameter('target_topic', '/interceptor/target')
        
        self.camera_topic = self.get_parameter('camera_topic').value
        self.display_window = self.get_parameter('display_window').value
        model_path = self.get_parameter('model_path').value
        conf_thresh = self.get_parameter('confidence_threshold').value
        nms_thresh = self.get_parameter('nms_threshold').value
        input_size = self.get_parameter('input_size').value
        target_topic = self.get_parameter('target_topic').value
        
        self.detector = YoloDetector(model_path, conf_thresh, nms_thresh, input_size)
        
        self.target_pub = self.create_publisher(PointStamped, target_topic, 10)
        
        self.image_sub = self.create_subscription(Image, self.camera_topic, self.image_callback, rclpy.qos.QoSProfile(depth=10, reliability=rclpy.qos.ReliabilityPolicy.RELIABLE))
        
        self.get_logger().info(f"Vision node (Python) baslatildi. Kamera bekleniyor: {self.camera_topic}")
        
    def image_callback(self, msg):
        try:
            frame = imgmsg_to_cv2(msg)
        except Exception as e:
            self.get_logger().error(f"cv_bridge_manual hatasi: {e}")
            return
            
        display_frame = frame.copy()
        info_text = f"Frame: {frame.shape[1]}x{frame.shape[0]}"
        cv2.putText(display_frame, info_text, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        
        detections = self.detector.detect(frame)
        
        target_msg = PointStamped()
        target_msg.header.stamp = self.get_clock().now().to_msg()
        target_msg.header.frame_id = "camera_link"
        target_msg.point.z = 0.0
        
        if detections:
            best_det = max(detections, key=lambda x: x['confidence'])
            bbox = best_det['bbox']
            
            x, y, w, h = bbox
            cv2.rectangle(display_frame, (x, y), (x + w, y + h), (0, 0, 255), 2)
            cv2.putText(display_frame, f"UAV: {best_det['confidence']:.2f}", (x, max(0, y - 5)), 
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
                        
            target_msg.point.x = float(x + w / 2.0)
            target_msg.point.y = float(y + h / 2.0)
            target_msg.point.z = float(best_det['confidence'])
            
        self.target_pub.publish(target_msg)
        
        if self.display_window:
            cv2.imshow("Interceptor Vision", display_frame)
            cv2.waitKey(1)

def main(args=None):
    rclpy.init(args=args)
    node = VisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.display_window:
            cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
