#include "interceptor_vision/vision_node.hpp"

namespace interceptor_vision
{

VisionNode::VisionNode(const rclcpp::NodeOptions & options)
: Node("vision_node", options)
{
  // ── Parametreleri tanımla ───────────────────────────────────────────────
  this->declare_parameter<std::string>("camera_topic", "/camera/image_raw");
  this->declare_parameter<bool>("display_window", true);
  this->declare_parameter<std::string>("model_path", "");
  this->declare_parameter<float>("confidence_threshold", 0.5f);
  this->declare_parameter<float>("nms_threshold", 0.45f);
  this->declare_parameter<int>("input_size", 640);
  this->declare_parameter<std::string>("target_topic", "/interceptor/target");

  camera_topic_ = this->get_parameter("camera_topic").as_string();
  display_window_ = this->get_parameter("display_window").as_bool();
  std::string model_path = this->get_parameter("model_path").as_string();
  float conf_thresh = this->get_parameter("confidence_threshold").as_double();
  float nms_thresh = this->get_parameter("nms_threshold").as_double();
  int input_size = this->get_parameter("input_size").as_int();
  std::string target_topic = this->get_parameter("target_topic").as_string();

  detector_ = std::make_unique<YoloDetector>(model_path, conf_thresh, nms_thresh, input_size);

  target_pub_ = this->create_publisher<geometry_msgs::msg::PointStamped>(target_topic, 10);

  RCLCPP_INFO(this->get_logger(), "Kamera topic: %s", camera_topic_.c_str());
  RCLCPP_INFO(this->get_logger(), "Görüntü penceresi: %s", display_window_ ? "AÇIK" : "KAPALI");

  // ── Kamera subscriber ─────────────────────────────────────────────────
  image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
    camera_topic_,
    rclcpp::QoS(10).reliable(),
    std::bind(&VisionNode::image_callback, this, std::placeholders::_1));

  RCLCPP_INFO(this->get_logger(), "Vision node başlatıldı. Kamera görüntüsü bekleniyor...");
}

VisionNode::~VisionNode()
{
  if (display_window_) {
    cv::destroyAllWindows();
  }
}

void VisionNode::image_callback(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
{
  // ── sensor_msgs::Image → cv::Mat dönüşümü ─────────────────────────────
  cv_bridge::CvImageConstPtr cv_ptr;
  try {
    cv_ptr = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::BGR8);
  } catch (const cv_bridge::Exception & e) {
    RCLCPP_ERROR(this->get_logger(), "cv_bridge dönüşüm hatası: %s", e.what());
    return;
  }

  const cv::Mat & frame = cv_ptr->image;

  if (frame.empty()) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
      "Boş frame alındı, atlanıyor.");
    return;
  }

  // ── Bilgi overlay ─────────────────────────────────────────────────────
  // Çerçevenin sol üst köşesine boyut bilgisi yaz
  cv::Mat display_frame = frame.clone();
  std::string info_text = "Frame: " + std::to_string(frame.cols) + "x" + std::to_string(frame.rows);
  cv::putText(display_frame, info_text, cv::Point(10, 25),
    cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 0), 2);

  // ── YOLO Inference ve Hedef Tespiti ───────────────────────────────────
  auto detections = detector_->detect(frame);

  geometry_msgs::msg::PointStamped target_msg;
  target_msg.header.stamp = this->get_clock()->now();
  target_msg.header.frame_id = "camera_link";
  target_msg.point.z = 0.0; // 0 = Target not found

  if (!detections.empty()) {
    // En yüksek güven skoruna sahip tespiti bul
    auto best_det = std::max_element(detections.begin(), detections.end(),
                                     [](const Detection& a, const Detection& b) {
                                       return a.confidence < b.confidence;
                                     });

    // Bounding box çiz
    cv::rectangle(display_frame, best_det->bbox, cv::Scalar(0, 0, 255), 2);
    std::string text = "UAV: " + std::to_string(best_det->confidence).substr(0, 4);
    cv::putText(display_frame, text, cv::Point(best_det->bbox.x, std::max(0, best_det->bbox.y - 5)),
                cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 0, 255), 2);

    // Merkez koordinatları (u, v) hesapla ve mesaja doldur
    target_msg.point.x = best_det->bbox.x + best_det->bbox.width / 2.0;
    target_msg.point.y = best_det->bbox.y + best_det->bbox.height / 2.0;
    target_msg.point.z = best_det->confidence; // confidence > 0 ise hedef var
  }

  target_pub_->publish(target_msg);

  // ── Görüntüyü ekrana bas ──────────────────────────────────────────────
  if (display_window_) {
    cv::imshow(WINDOW_NAME, display_frame);
    cv::waitKey(1);
  }
}

}  // namespace interceptor_vision

// ── main ──────────────────────────────────────────────────────────────────────
int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<interceptor_vision::VisionNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
