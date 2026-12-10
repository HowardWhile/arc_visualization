#pragma once

#include <QImage>
#include <opencv2/core.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <string>
#include <variant>

namespace arc_rqt_plugins
{
using ImageMessage = std::variant<
  sensor_msgs::msg::Image::ConstSharedPtr,
  sensor_msgs::msg::CompressedImage::ConstSharedPtr>;

enum class Mode { Auto, Image, Depth };
struct Settings
{
  Mode mode = Mode::Auto;
  bool automatic = true;
  double minimum = 0.0;
  double maximum = 10.0;
};
struct ImageResult
{
  QImage image;
  cv::Mat values;
  std::string encoding;
  std::string error;
  bool depth = false;
  bool valid = false;
  double minimum = 0.0;
  double maximum = 0.0;
  double data_minimum = 0.0;
  double data_maximum = 0.0;
};
QColor depthColor(int level);
ImageResult process(const sensor_msgs::msg::Image & message, const Settings & settings);
ImageResult process(const sensor_msgs::msg::CompressedImage & message, const Settings & settings);
}
