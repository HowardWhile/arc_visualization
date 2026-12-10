#include "image_processor.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <sstream>
#include <utility>
#include <vector>
#include <cv_bridge/cv_bridge.hpp>
#include <compressed_depth_image_transport/codec.hpp>
#include <compressed_depth_image_transport/compression_common.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace arc_rqt_plugins
{
namespace
{
// Validate RVL before calling the transport decoder, whose reader has no payload length.
class RvlReader
{
public:
  RvlReader(const uint8_t * data, size_t size) : data_(data), size_(size) {}
  uint32_t integer()
  {
    uint32_t value = 0;
    for (unsigned shift = 0; shift <= 30; shift += 3) {
      if (!remaining_) {
        if (size_ < 4) {throw std::runtime_error("Truncated RVL payload");}
        std::memcpy(&word_, data_, 4);
        data_ += 4; size_ -= 4; remaining_ = 8;
      }
      const uint32_t nibble = word_ >> 28;
      word_ <<= 4; --remaining_;
      if (shift == 30 && (nibble & 7) > 3) {throw std::runtime_error("RVL integer overflow");}
      value |= (nibble & 7) << shift;
      if (!(nibble & 8)) {return value;}
    }
    throw std::runtime_error("Invalid RVL integer");
  }
private:
  const uint8_t * data_;
  size_t size_;
  uint32_t word_ = 0;
  unsigned remaining_ = 0;
};

void validateCompressedDepth(const sensor_msgs::msg::CompressedImage & message)
{
  using compressed_depth_image_transport::ConfigHeader;
  std::istringstream format(message.format);
  std::string encoding, transport, codec, extra;
  format >> encoding >> transport >> codec >> extra;
  if ((encoding != "16UC1;" && encoding != "32FC1;") || transport != "compressedDepth" ||
    (!codec.empty() && codec != "png" && codec != "rvl") || !extra.empty() ||
    message.data.size() <= sizeof(ConfigHeader))
  {throw std::runtime_error("Malformed compressedDepth format or header");}
  ConfigHeader config;
  std::memcpy(&config, message.data.data(), sizeof(config));
  if (encoding == "32FC1;" && (config.format != compressed_depth_image_transport::INV_DEPTH ||
    !std::isfinite(config.depthParam[0]) || config.depthParam[0] <= 0 || !std::isfinite(config.depthParam[1])))
  {throw std::runtime_error("Invalid compressedDepth quantization parameters");}
  const uint8_t * payload = message.data.data() + sizeof(config);
  const size_t length = message.data.size() - sizeof(config);
  if (codec != "rvl") {
    const uint8_t signature[] = {137, 80, 78, 71, 13, 10, 26, 10};
    if (length < sizeof(signature) || length > static_cast<size_t>(std::numeric_limits<int>::max()) ||
      std::memcmp(payload, signature, sizeof(signature)) != 0) {
      throw std::runtime_error("Malformed compressedDepth PNG payload");
    }
    const cv::Mat bytes(1, static_cast<int>(length), CV_8UC1, const_cast<uint8_t *>(payload));
    const cv::Mat decoded = cv::imdecode(bytes, cv::IMREAD_UNCHANGED);
    if (decoded.empty() || decoded.type() != CV_16UC1) {
      throw std::runtime_error("compressedDepth PNG is not 16-bit single-channel");
    }
    return;
  }
  if (length < 12) {throw std::runtime_error("Truncated compressedDepth RVL header");}
  uint32_t width, height;
  std::memcpy(&width, payload, 4); std::memcpy(&height, payload + 4, 4);
  const uint64_t count = static_cast<uint64_t>(width) * height;
  if (!width || !height || width > 16384 || height > 16384 || count > 16777216) {
    throw std::runtime_error("Invalid compressedDepth RVL dimensions");
  }
  RvlReader reader(payload + 8, length - 8);
  uint64_t position = 0;
  int64_t previous = 0;
  while (position < count) {
    const uint32_t zeros = reader.integer();
    if (zeros > count - position) {throw std::runtime_error("RVL zero run exceeds image");}
    position += zeros;
    const uint32_t nonzeros = reader.integer();
    if (nonzeros > count - position || (!zeros && !nonzeros)) {throw std::runtime_error("Invalid RVL run");}
    for (uint32_t i = 0; i < nonzeros; ++i) {
      const uint32_t value = reader.integer();
      previous += (value & 1) ? -static_cast<int64_t>((static_cast<uint64_t>(value) + 1) / 2) : value / 2;
      if (previous <= 0 || previous > 65535) {throw std::runtime_error("Invalid RVL depth sample");}
      ++position;
    }
  }
}
std::pair<double, double> percentileRange(std::vector<double> & samples)
{
  const size_t n = samples.size();
  const size_t low_index = static_cast<size_t>(std::floor(0.02 * static_cast<double>(n - 1)));
  const size_t high_index = static_cast<size_t>(std::ceil(0.98 * static_cast<double>(n - 1)));
  std::nth_element(
    samples.begin(),
    samples.begin() + static_cast<std::ptrdiff_t>(low_index),
    samples.end());
  const double low = samples[low_index];
  std::nth_element(
    samples.begin() + static_cast<std::ptrdiff_t>(low_index),
    samples.begin() + static_cast<std::ptrdiff_t>(high_index),
    samples.end());
  return {low, samples[high_index]};
}
}

QColor depthColor(int level)
{
  static const std::array<QColor, 256> lut = []() {
    cv::Mat ramp(1, 256, CV_8UC1);
    for (int i = 0; i < 256; ++i) {
      ramp.at<uint8_t>(0, i) = static_cast<uint8_t>(255 - i);
    }
    cv::Mat mapped;
    cv::applyColorMap(ramp, mapped, cv::COLORMAP_TURBO);
    std::array<QColor, 256> colors;
    for (int i = 0; i < 256; ++i) {
      const cv::Vec3b bgr = mapped.at<cv::Vec3b>(0, i);
      colors[static_cast<size_t>(i)] = QColor(bgr[2], bgr[1], bgr[0]);
    }
    return colors;
  }();
  return lut[static_cast<size_t>(std::clamp(level, 0, 255))];
}

ImageResult process(const sensor_msgs::msg::CompressedImage & message, const Settings & settings)
{
  try {
    if (message.format.find("compressedDepth") != std::string::npos) {
      validateCompressedDepth(message);
      auto raw = compressed_depth_image_transport::decodeCompressedDepthImage(message);
      if (raw) {return process(*raw, settings);}
      ImageResult result;
      result.error = "compressedDepth decoding failed";
      return result;
    }
    auto decoded = cv_bridge::toCvCopy(message, "rgb8");
    auto raw = decoded->toImageMsg();
    return process(*raw, settings);
  } catch (const std::exception & e) {
    ImageResult result;
    result.error = std::string("Compressed image decoding failed: ") + e.what();
    return result;
  }
}
ImageResult process(const sensor_msgs::msg::Image & message, const Settings & settings)
{
  ImageResult result;
  result.encoding = message.encoding;
  try {
    const bool numeric = message.encoding == "16UC1" || message.encoding == "32FC1";
    result.depth = settings.mode == Mode::Depth || (settings.mode == Mode::Auto && numeric);
    if (result.depth && !numeric) {
      result.error = "Depth mode requires 16UC1 or 32FC1: " + message.encoding;
      return result;
    }
    if (!numeric) {
      result.values = cv_bridge::toCvCopy(message)->image.clone();
      auto image = cv_bridge::toCvCopy(message, "rgb8")->image;
      result.image = QImage(image.data, image.cols, image.rows, static_cast<int>(image.step), QImage::Format_RGB888).copy();
      result.valid = true;
      return result;
    }
    auto raw = cv_bridge::toCvCopy(message)->image;
    raw.convertTo(result.values, CV_64F, result.depth && message.encoding == "16UC1" ? 0.001 : 1.0);
    if (result.depth && message.encoding == "16UC1") {
      result.values.setTo(
        std::numeric_limits<double>::quiet_NaN(),
        raw == std::numeric_limits<uint16_t>::max());
    }
    double low = std::numeric_limits<double>::infinity();
    double high = -low;
    std::vector<double> samples;
    const bool use_percentile = settings.automatic;
    if (use_percentile) {
      samples.reserve(static_cast<size_t>(raw.rows) * static_cast<size_t>(raw.cols));
    }
    for (int y = 0; y < raw.rows; ++y) {
      for (int x = 0; x < raw.cols; ++x) {
        const double value = result.values.at<double>(y, x);
        if (std::isfinite(value) && (!result.depth || value > 0)) {
          if (use_percentile) {samples.push_back(value);}
          low = std::min(low, value);
          high = std::max(high, value);
          result.valid = true;
        }
      }
    }
    if (use_percentile && !samples.empty()) {
      const auto [p_low, p_high] = percentileRange(samples);
      if (p_low < p_high) {
        low = p_low;
        high = p_high;
      }
    }
    if (!settings.automatic) {
      if (!(settings.minimum < settings.maximum)) {
        result.error = result.depth ? "Invalid depth range" : "Invalid image range";
        return result;
      }
      low = settings.minimum;
      high = settings.maximum;
    }
    result.minimum = result.valid ? low : 0;
    result.maximum = result.valid ? high : 0;
    result.image = QImage(raw.cols, raw.rows, QImage::Format_RGB888);
    result.image.fill(Qt::black);
    for (int y = 0; y < raw.rows; ++y) {
      for (int x = 0; x < raw.cols; ++x) {
        const double value = result.values.at<double>(y, x);
        if (!std::isfinite(value) || (result.depth && value <= 0)) {continue;}
        const double t = high == low ? 0.5 : std::clamp((value - low) / (high - low), 0.0, 1.0);
        const int v = static_cast<int>(std::lround(t * 255));
        result.image.setPixelColor(x, y, result.depth ? depthColor(v) : QColor(v, v, v));
      }
    }
  } catch (const std::exception & e) {
    result.error = message.encoding + ": " + e.what();
  }
  return result;
}
}
