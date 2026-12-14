#pragma once

#include "image_processor.h"
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <QString>

namespace arc_rqt_plugins
{
struct StreamStats
{
  bool has_received = false;
  double hz = 0.0;
  double bytes_per_sec = 0.0;
  double elapsed_sec = 0.0;
  bool qos_error = false;
};

enum class SubscribeStatus
{
  Empty,
  WaitingForPublisher,
  Subscribed,
  Error
};

struct SubscribeResult
{
  SubscribeStatus status = SubscribeStatus::Empty;
  QString error;
};

class ImageSubscriber
{
public:
  explicit ImageSubscriber(rclcpp::Node::SharedPtr node);

  static std::vector<std::string> listImageTopics(const rclcpp::Node::SharedPtr & node);
  static QString formatBandwidth(double bytes_per_sec);

  SubscribeResult subscribe(
    const QString & topic_name,
    bool reliable,
    std::function<void(ImageMessage)> on_message);
  void unsubscribe();
  bool pollPublisherChanged();
  StreamStats stats() const;
  std::optional<ImageMessage> takePending();
  const QString & subscriptionError() const {return subscription_error_;}

private:
  struct Reception
  {
    std::mutex mutex;
    std::optional<ImageMessage> pending;
    std::chrono::steady_clock::time_point last_received{};
    double hz = 0.0;
    double bytes_per_sec = 0.0;
    bool qos_error = false;
  };

  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr raw_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr compressed_sub_;
  std::shared_ptr<Reception> reception_;
  bool subscribed_compressed_ = false;
  QString subscription_error_;
  std::string resolved_topic_;
  std::chrono::steady_clock::time_point last_graph_check_{};
};
}
