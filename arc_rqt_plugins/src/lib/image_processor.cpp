#include "image_processor.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <sstream>
#include <utility>
#include <vector>
#if __has_include(<cv_bridge/cv_bridge.hpp>)
#include <cv_bridge/cv_bridge.hpp>
#else
#include <cv_bridge/cv_bridge.h>
#endif
#if __has_include(<compressed_depth_image_transport/codec.hpp>)
#include <compressed_depth_image_transport/codec.hpp>
#else
#include <compressed_depth_image_transport/codec.h>
#endif
#if __has_include(<compressed_depth_image_transport/compression_common.hpp>)
#include <compressed_depth_image_transport/compression_common.hpp>
#else
#include <compressed_depth_image_transport/compression_common.h>
#endif
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace arc_rqt_plugins
{
namespace
{
const std::array<std::array<uint8_t, 3>, 256> & depthRgbLut()
{
  static const std::array<std::array<uint8_t, 3>, 256> lut = []() {
    cv::Mat ramp(1, 256, CV_8UC1);
    for (int i = 0; i < 256; ++i) {
      ramp.at<uint8_t>(0, i) = static_cast<uint8_t>(255 - i);
    }
    cv::Mat mapped;
    cv::applyColorMap(ramp, mapped, cv::COLORMAP_TURBO);
    std::array<std::array<uint8_t, 3>, 256> colors{};
    for (int i = 0; i < 256; ++i) {
      const cv::Vec3b bgr = mapped.at<cv::Vec3b>(0, i);
      colors[static_cast<size_t>(i)] = {bgr[2], bgr[1], bgr[0]};
    }
    return colors;
  }();
  return lut;
}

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

struct ValidatedCompressedDepth
{
  cv::Mat decoded_16uc1;
};

ValidatedCompressedDepth validateCompressedDepth(const sensor_msgs::msg::CompressedImage & message)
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
    cv::Mat decoded = cv::imdecode(bytes, cv::IMREAD_UNCHANGED);
    if (decoded.empty() || decoded.type() != CV_16UC1) {
      throw std::runtime_error("compressedDepth PNG is not 16-bit single-channel");
    }
    if (encoding == "16UC1;") {
      return {std::move(decoded)};
    }
    return {};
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
  return {};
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

QImage copyRgbMatToQImage(const cv::Mat & rgb)
{
  QImage image(rgb.cols, rgb.rows, QImage::Format_RGB888);
  const size_t row_bytes = static_cast<size_t>(rgb.cols) * 3;
  for (int y = 0; y < rgb.rows; ++y) {
    std::memcpy(image.scanLine(y), rgb.ptr<uint8_t>(y), row_bytes);
  }
  return image;
}

ImageResult processNumericMat(
  const cv::Mat & raw, const std::string & encoding, const Settings & settings)
{
  ImageResult result;
  result.encoding = encoding;
  result.depth = settings.mode == Mode::Depth || settings.mode == Mode::Auto;

  const int rows = raw.rows;
  const int cols = raw.cols;
  result.values.create(rows, cols, CV_64F);

  double low = std::numeric_limits<double>::infinity();
  double high = -low;

  if (encoding == "16UC1") {
    const double scale = result.depth ? 0.001 : 1.0;
    const bool is_depth = result.depth;
    std::vector<uint32_t> hist(65536, 0);
    size_t valid_count = 0;
    uint16_t min_u = 65535;
    uint16_t max_u = 0;
    constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

    for (int y = 0; y < rows; ++y) {
      const uint16_t * src = raw.ptr<uint16_t>(y);
      double * dst = result.values.ptr<double>(y);
      for (int x = 0; x < cols; ++x) {
        const uint16_t u = src[x];
        if (is_depth && u == 65535) {
          dst[x] = kNaN;
          continue;
        }
        const double value = static_cast<double>(u) * scale;
        dst[x] = value;
        if (!is_depth || u > 0) {
          ++hist[u];
          ++valid_count;
          if (u < min_u) {min_u = u;}
          if (u > max_u) {max_u = u;}
        }
      }
    }

    if (valid_count > 0) {
      result.valid = true;
      low = static_cast<double>(min_u) * scale;
      high = static_cast<double>(max_u) * scale;
      const size_t low_index = static_cast<size_t>(std::floor(0.02 * static_cast<double>(valid_count - 1)));
      const size_t high_index = static_cast<size_t>(std::ceil(0.98 * static_cast<double>(valid_count - 1)));
      size_t acc = 0;
      uint16_t p_low_u = min_u;
      uint16_t p_high_u = max_u;
      bool found_low = false;
      for (uint32_t u = min_u; u <= max_u; ++u) {
        acc += hist[u];
        if (!found_low && acc > low_index) {
          p_low_u = static_cast<uint16_t>(u);
          found_low = true;
        }
        if (acc > high_index) {
          p_high_u = static_cast<uint16_t>(u);
          break;
        }
      }
      if (p_low_u < p_high_u) {
        low = static_cast<double>(p_low_u) * scale;
        high = static_cast<double>(p_high_u) * scale;
      }
    }
  } else {
    const bool is_depth = result.depth;
    std::vector<double> samples;
    samples.reserve(static_cast<size_t>(rows) * static_cast<size_t>(cols));
    for (int y = 0; y < rows; ++y) {
      const float * src = raw.ptr<float>(y);
      double * dst = result.values.ptr<double>(y);
      for (int x = 0; x < cols; ++x) {
        const double value = static_cast<double>(src[x]);
        dst[x] = value;
        if (std::isfinite(value) && (!is_depth || value > 0.0)) {
          samples.push_back(value);
          low = std::min(low, value);
          high = std::max(high, value);
          result.valid = true;
        }
      }
    }
    if (!samples.empty()) {
      const auto [p_low, p_high] = percentileRange(samples);
      if (p_low < p_high) {
        low = p_low;
        high = p_high;
      }
    }
  }

  result.data_minimum = result.valid ? low : 0.0;
  result.data_maximum = result.valid ? high : 0.0;
  if (!settings.automatic) {
    if (!(settings.minimum < settings.maximum)) {
      result.error = result.depth ? "Invalid depth range" : "Invalid image range";
      return result;
    }
    low = settings.minimum;
    high = settings.maximum;
  }
  result.minimum = result.valid ? low : 0.0;
  result.maximum = result.valid ? high : 0.0;

  result.image = QImage(cols, rows, QImage::Format_RGB888);
  const auto & lut = depthRgbLut();
  const bool is_depth = result.depth;
  const bool constant = high == low;
  const double inv_span = constant ? 0.0 : 255.0 / (high - low);

  for (int y = 0; y < rows; ++y) {
    const double * src = result.values.ptr<double>(y);
    uint8_t * dst = result.image.scanLine(y);
    for (int x = 0; x < cols; ++x) {
      const double value = src[x];
      if (!std::isfinite(value) || (is_depth && value <= 0.0)) {
        dst[0] = 0;
        dst[1] = 0;
        dst[2] = 0;
      } else {
        int v = 128;
        if (!constant) {
          const double scaled = (value - low) * inv_span;
          v = scaled <= 0.0 ? 0 : scaled >= 255.0 ? 255 : static_cast<int>(scaled + 0.5);
        }
        if (is_depth) {
          const auto & rgb = lut[static_cast<size_t>(v)];
          dst[0] = rgb[0];
          dst[1] = rgb[1];
          dst[2] = rgb[2];
        } else {
          const uint8_t gray = static_cast<uint8_t>(v);
          dst[0] = gray;
          dst[1] = gray;
          dst[2] = gray;
        }
      }
      dst += 3;
    }
  }
  return result;
}
}

QColor depthColor(int level)
{
  const auto & rgb = depthRgbLut()[static_cast<size_t>(std::clamp(level, 0, 255))];
  return QColor(rgb[0], rgb[1], rgb[2]);
}

ImageResult process(const sensor_msgs::msg::CompressedImage & message, const Settings & settings)
{
  try {
    if (message.format.find("compressedDepth") != std::string::npos) {
      auto validated = validateCompressedDepth(message);
      if (!validated.decoded_16uc1.empty()) {
        return processNumericMat(validated.decoded_16uc1, "16UC1", settings);
      }
      auto raw = compressed_depth_image_transport::decodeCompressedDepthImage(message);
      if (raw) {return process(*raw, settings);}
      ImageResult result;
      result.error = "compressedDepth decoding failed";
      return result;
    }
    ImageResult result;
    result.encoding = "rgb8";
    result.depth = settings.mode == Mode::Depth;
    if (result.depth) {
      result.error = "Depth mode requires 16UC1 or 32FC1: rgb8";
      return result;
    }
    auto decoded = cv_bridge::toCvCopy(message, "rgb8");
    result.values = decoded->image;
    result.image = copyRgbMatToQImage(result.values);
    result.valid = true;
    return result;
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
      result.values = cv_bridge::toCvCopy(message)->image;
      if (message.encoding == "rgb8") {
        result.image = copyRgbMatToQImage(result.values);
      } else if (message.encoding == "bgr8") {
        result.image = QImage(result.values.cols, result.values.rows, QImage::Format_RGB888);
        cv::Mat rgb_view(
          result.values.rows, result.values.cols, CV_8UC3,
          result.image.bits(), static_cast<size_t>(result.image.bytesPerLine()));
        cv::cvtColor(result.values, rgb_view, cv::COLOR_BGR2RGB);
      } else {
        auto image = cv_bridge::toCvCopy(message, "rgb8")->image;
        result.image = copyRgbMatToQImage(image);
      }
      result.valid = true;
      return result;
    }
    const auto raw_ptr = cv_bridge::toCvShare(message, std::shared_ptr<const void>());
    return processNumericMat(raw_ptr->image, message.encoding, settings);
  } catch (const std::exception & e) {
    result.error = message.encoding + ": " + e.what();
  }
  return result;
}
}
