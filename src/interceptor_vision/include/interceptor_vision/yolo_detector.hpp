#ifndef INTERCEPTOR_VISION__YOLO_DETECTOR_HPP_
#define INTERCEPTOR_VISION__YOLO_DETECTOR_HPP_

#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

namespace interceptor_vision
{

struct Detection {
  cv::Rect bbox;
  float confidence;
  int class_id;
};

class YoloDetector {
public:
  YoloDetector(const std::string& model_path,
               float conf_threshold = 0.5f,
               float nms_threshold = 0.45f,
               int input_size = 640);

  std::vector<Detection> detect(const cv::Mat& frame);

private:
  cv::dnn::Net net_;
  float conf_threshold_;
  float nms_threshold_;
  int input_size_;

  cv::Mat format_to_square(const cv::Mat& source);
};

}  // namespace interceptor_vision

#endif  // INTERCEPTOR_VISION__YOLO_DETECTOR_HPP_
