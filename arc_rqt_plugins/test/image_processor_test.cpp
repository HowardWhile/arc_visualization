#include <gtest/gtest.h>
#include <cv_bridge/cv_bridge.hpp>
#include <compressed_depth_image_transport/codec.hpp>
#include <compressed_depth_image_transport/compression_common.hpp>
#include <opencv2/imgcodecs.hpp>
#include <cstring>
#include <limits>
#include "image_processor.h"

TEST(ImageProcessor, DepthRangeAndInvalidValues)
{
  cv::Mat values = (cv::Mat_<uint16_t>(1, 4) << 0, 1000, 2000, 3000);
  auto message = cv_bridge::CvImage(std_msgs::msg::Header(), "16UC1", values).toImageMsg();
  auto result = arc_rqt_plugins::process(*message, {});
  ASSERT_TRUE(result.error.empty()) << result.error;
  EXPECT_DOUBLE_EQ(result.minimum, 1.0);
  EXPECT_DOUBLE_EQ(result.maximum, 3.0);
  EXPECT_EQ(result.image.pixelColor(0, 0), QColor(0, 0, 0));
  EXPECT_EQ(result.image.pixelColor(1, 0), QColor(255, 0, 0));
  EXPECT_EQ(result.image.pixelColor(3, 0), QColor(0, 0, 255));
}

TEST(ImageProcessor, CompressedDepthUsesProtocolDecoder)
{
  cv::Mat values = (cv::Mat_<uint16_t>(1, 2) << 1000, 3000);
  auto raw = cv_bridge::CvImage(std_msgs::msg::Header(), "16UC1", values).toImageMsg();
  auto compressed = compressed_depth_image_transport::encodeCompressedDepthImage(*raw);
  ASSERT_NE(compressed, nullptr);
  auto result = arc_rqt_plugins::process(*compressed, {});
  ASSERT_TRUE(result.error.empty()) << result.error;
  EXPECT_DOUBLE_EQ(result.minimum, 1.0);
  EXPECT_DOUBLE_EQ(result.maximum, 3.0);
}

TEST(ImageProcessor, InvalidAndConstantDepth)
{
  cv::Mat values = (cv::Mat_<float>(1, 3) << 0.0f, 2.0f, 2.0f);
  auto raw = cv_bridge::CvImage(std_msgs::msg::Header(), "32FC1", values).toImageMsg();
  auto result = arc_rqt_plugins::process(*raw, {});
  ASSERT_TRUE(result.valid);
  EXPECT_DOUBLE_EQ(result.minimum, 2.0);
  EXPECT_DOUBLE_EQ(result.maximum, 2.0);
  EXPECT_EQ(result.image.pixelColor(0, 0), QColor(0, 0, 0));
  EXPECT_EQ(result.image.pixelColor(1, 0), QColor(127, 0, 128));
  values.setTo(0);
  raw = cv_bridge::CvImage(std_msgs::msg::Header(), "32FC1", values).toImageMsg();
  result = arc_rqt_plugins::process(*raw, {});
  EXPECT_FALSE(result.valid);
  EXPECT_EQ(result.image.pixelColor(1, 0), QColor(0, 0, 0));
}

TEST(ImageProcessor, ManualRangeClampsAndImageModePreservesNegativeValues)
{
  cv::Mat values = (cv::Mat_<float>(1, 5) << -1, 0, 0.3f, 1, 6);
  auto raw = cv_bridge::CvImage(std_msgs::msg::Header(), "32FC1", values).toImageMsg();
  arc_rqt_plugins::Settings settings;
  settings.automatic = false;
  settings.minimum = 0.5;
  settings.maximum = 5;
  auto result = arc_rqt_plugins::process(*raw, settings);
  ASSERT_TRUE(result.error.empty());
  EXPECT_EQ(result.image.pixelColor(0, 0), QColor(0, 0, 0));
  EXPECT_EQ(result.image.pixelColor(2, 0), QColor(255, 0, 0));
  EXPECT_EQ(result.image.pixelColor(4, 0), QColor(0, 0, 255));
  settings.mode = arc_rqt_plugins::Mode::Image;
  result = arc_rqt_plugins::process(*raw, settings);
  EXPECT_EQ(result.image.pixelColor(0, 0), QColor(0, 0, 0));
  EXPECT_EQ(result.image.pixelColor(4, 0), QColor(255, 255, 255));
  EXPECT_DOUBLE_EQ(result.values.at<double>(0, 0), -1);
}

TEST(ImageProcessor, ColorAndUnsupportedEncoding)
{
  cv::Mat colors = (cv::Mat_<cv::Vec3b>(1, 1) << cv::Vec3b(10, 20, 30));
  auto raw = cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", colors).toImageMsg();
  auto result = arc_rqt_plugins::process(*raw, {});
  ASSERT_TRUE(result.error.empty());
  EXPECT_EQ(result.image.pixelColor(0, 0), QColor(30, 20, 10));
  EXPECT_EQ(result.values.at<cv::Vec3b>(0, 0), cv::Vec3b(10, 20, 30));
  raw->encoding = "unsupported_encoding";
  result = arc_rqt_plugins::process(*raw, {});
  EXPECT_TRUE(result.image.isNull());
  EXPECT_NE(result.error.find("unsupported_encoding"), std::string::npos);
}

TEST(ImageProcessor, CompressedColorPngAndJpeg)
{
  cv::Mat bgr(16, 16, CV_8UC3, cv::Scalar(10, 20, 220));
  for (const std::string format : {".png", ".jpg"}) {
    sensor_msgs::msg::CompressedImage compressed;
    compressed.format = format == ".png" ? "bgr8; png compressed bgr8" : "bgr8; jpeg compressed bgr8";
    ASSERT_TRUE(cv::imencode(format, bgr, compressed.data));
    auto result = arc_rqt_plugins::process(compressed, {});
    ASSERT_TRUE(result.error.empty()) << result.error;
    ASSERT_EQ(result.image.size(), QSize(16, 16));
    const QColor color = result.image.pixelColor(0, 0);
    EXPECT_NEAR(color.red(), 220, format == ".png" ? 0 : 3);
    EXPECT_NEAR(color.green(), 20, format == ".png" ? 0 : 3);
    EXPECT_NEAR(color.blue(), 10, format == ".png" ? 0 : 3);
    const auto pixel = result.values.at<cv::Vec3b>(0, 0);
    EXPECT_EQ(pixel[0], color.red());
    EXPECT_EQ(pixel[1], color.green());
    EXPECT_EQ(pixel[2], color.blue());
  }
}

TEST(ImageProcessor, FloatCompressedDepthAndInvalidValues)
{
  cv::Mat values = (cv::Mat_<float>(1, 6) << 0.0f, -1.0f,
    std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity(), 1.0f, 2.0f);
  auto raw = cv_bridge::CvImage(std_msgs::msg::Header(), "32FC1", values).toImageMsg();
  auto result = arc_rqt_plugins::process(*raw, {});
  ASSERT_TRUE(result.valid);
  EXPECT_DOUBLE_EQ(result.minimum, 1);
  EXPECT_DOUBLE_EQ(result.maximum, 2);
  for (int x = 0; x < 4; ++x) {EXPECT_EQ(result.image.pixelColor(x, 0), QColor(0, 0, 0));}

  cv::Mat valid = (cv::Mat_<float>(1, 2) << 1.0f, 2.0f);
  raw = cv_bridge::CvImage(std_msgs::msg::Header(), "32FC1", valid).toImageMsg();
  for (const std::string & format : {std::string("png"), std::string("rvl")}) {
    auto compressed = compressed_depth_image_transport::encodeCompressedDepthImage(*raw, format);
    ASSERT_NE(compressed, nullptr);
    result = arc_rqt_plugins::process(*compressed, {});
    ASSERT_TRUE(result.error.empty()) << format << ": " << result.error;
    EXPECT_NEAR(result.minimum, 1, 0.01);
    EXPECT_NEAR(result.maximum, 2, 0.01);
  }
}

TEST(ImageProcessor, RejectsMalformedCompressedDepth)
{
  sensor_msgs::msg::CompressedImage message;
  message.format = "16UC1; compressedDepth rvl";
  const size_t header = sizeof(compressed_depth_image_transport::ConfigHeader);
  message.data.resize(header + 12, 0);
  // A huge image must be rejected before the transport decoder allocates it.
  const uint32_t width = 0xffffffffU, height = 2;
  std::memcpy(message.data.data() + header, &width, sizeof(width));
  std::memcpy(message.data.data() + header + 4, &height, sizeof(height));
  auto result = arc_rqt_plugins::process(message, {});
  EXPECT_TRUE(result.image.isNull());
  EXPECT_FALSE(result.error.empty());
  message.format = "16UC1; compressedDepth png";
  message.data.clear();
  result = arc_rqt_plugins::process(message, {});
  EXPECT_TRUE(result.image.isNull());
  EXPECT_FALSE(result.error.empty());
}
