#ifndef INTERCEPTOR_VISION__VISION_NODE_HPP_
#define INTERCEPTOR_VISION__VISION_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>

#include "interceptor_vision/yolo_detector.hpp"

#include <string>

namespace interceptor_vision
{

/**
 * @brief Kamera görüntüsünü alıp ekrana basan ROS 2 node'u.
 *
 * Bu node, Gazebo kamerasından ros_gz_bridge üzerinden gelen
 * sensor_msgs/msg/Image mesajlarını alır, cv_bridge ile OpenCV
 * formatına çevirir ve imshow ile ekrana basar.
 *
 * Aşama 2'de YOLO/ONNX inference eklenecektir.
 */
class VisionNode : public rclcpp::Node
{
public:
  explicit VisionNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~VisionNode() override;

private:
  /// Kamera görüntüsü callback'i
  void image_callback(const sensor_msgs::msg::Image::ConstSharedPtr & msg);

  // ── Publishers ──────────────────────────────────────────────────────────
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr target_pub_;

  // ── Subscribers ─────────────────────────────────────────────────────────
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;

  // ── Parameters ──────────────────────────────────────────────────────────
  std::string camera_topic_;
  bool display_window_;

  // ── State ───────────────────────────────────────────────────────────────
  static constexpr const char * WINDOW_NAME = "Interceptor Vision";
  std::unique_ptr<YoloDetector> detector_;
};

}  // namespace interceptor_vision

#endif  // INTERCEPTOR_VISION__VISION_NODE_HPP_
