#include "interceptor_vision/yolo_detector.hpp"

namespace interceptor_vision
{

YoloDetector::YoloDetector(const std::string& model_path, float conf_threshold, float nms_threshold, int input_size)
: conf_threshold_(conf_threshold), nms_threshold_(nms_threshold), input_size_(input_size)
{
  if (!model_path.empty()) {
    net_ = cv::dnn::readNetFromONNX(model_path);
  }
}

cv::Mat YoloDetector::format_to_square(const cv::Mat& source)
{
  int col = source.cols;
  int row = source.rows;
  int _max = std::max(col, row);
  cv::Mat result = cv::Mat::zeros(_max, _max, CV_8UC3);
  source.copyTo(result(cv::Rect(0, 0, col, row)));
  return result;
}

std::vector<Detection> YoloDetector::detect(const cv::Mat& frame)
{
  std::vector<Detection> detections;
  if (net_.empty() || frame.empty()) {
    return detections;
  }

  cv::Mat input_image = format_to_square(frame);
  cv::Mat blob;
  cv::dnn::blobFromImage(input_image, blob, 1.0 / 255.0, cv::Size(input_size_, input_size_), cv::Scalar(), true, false);
  net_.setInput(blob);

  std::vector<cv::Mat> outputs;
  net_.forward(outputs, net_.getUnconnectedOutLayersNames());

  // YOLOv8 / YOLOv11 ONNX format: [1, 4 + classes, predictions]
  int dimensions = outputs[0].size[1];
  int rows = outputs[0].size[2];

  cv::Mat out_mat(dimensions, rows, CV_32F, outputs[0].data);
  cv::transpose(out_mat, out_mat);
  float* data = (float*)out_mat.data;

  float x_factor = input_image.cols / (float)input_size_;
  float y_factor = input_image.rows / (float)input_size_;

  std::vector<int> class_ids;
  std::vector<float> confidences;
  std::vector<cv::Rect> boxes;

  for (int i = 0; i < rows; ++i) {
    float* classes_scores = data + 4;
    cv::Mat scores(1, dimensions - 4, CV_32FC1, classes_scores);
    cv::Point class_id;
    double max_class_score;
    cv::minMaxLoc(scores, 0, &max_class_score, 0, &class_id);

    if (max_class_score > conf_threshold_) {
      confidences.push_back(max_class_score);
      class_ids.push_back(class_id.x);

      float x = data[0];
      float y = data[1];
      float w = data[2];
      float h = data[3];

      int left = int((x - 0.5 * w) * x_factor);
      int top = int((y - 0.5 * h) * y_factor);
      int width = int(w * x_factor);
      int height = int(h * y_factor);

      boxes.push_back(cv::Rect(left, top, width, height));
    }
    data += dimensions;
  }

  std::vector<int> nms_result;
  cv::dnn::NMSBoxes(boxes, confidences, conf_threshold_, nms_threshold_, nms_result);

  for (int idx : nms_result) {
    Detection result;
    result.class_id = class_ids[idx];
    result.confidence = confidences[idx];
    result.bbox = boxes[idx];
    detections.push_back(result);
  }

  return detections;
}

}  // namespace interceptor_vision
