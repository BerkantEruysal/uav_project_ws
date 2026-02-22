#include "interceptor_vision/vision_node.hpp"

namespace interceptor_vision
{

VisionNode::VisionNode(const rclcpp::NodeOptions & options)
: Node("vision_node", options)
{
  // ── Parametreleri tanımla ───────────────────────────────────────────────
  this->declare_parameter<std::string>("camera_topic", "/camera/image_raw");
  this->declare_parameter<bool>("display_window", true);

  camera_topic_ = this->get_parameter("camera_topic").as_string();
  display_window_ = this->get_parameter("display_window").as_bool();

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

  // TODO [Aşama 2]: YOLO/ONNX inference burada çağrılacak
  // TODO [Aşama 2]: Tespit sonuçları burada topic'e yayınlanacak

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
