#include "image_subscriber.h"

#include <algorithm>

namespace arc_rqt_plugins
{
namespace
{
std::optional<bool> publisherIsCompressed(
  const rclcpp::Node::SharedPtr & node, const std::string & topic, bool current)
{
  bool raw = false;
  bool compressed = false;
  for (const auto & publisher : node->get_publishers_info_by_topic(topic)) {
    raw |= publisher.topic_type() == "sensor_msgs/msg/Image";
    compressed |= publisher.topic_type() == "sensor_msgs/msg/CompressedImage";
  }
  if (raw && compressed) {return current;}
  if (raw || compressed) {return compressed;}
  return std::nullopt;
}
}

ImageSubscriber::ImageSubscriber(rclcpp::Node::SharedPtr node)
: node_(std::move(node)),
  reception_(std::make_shared<Reception>())
{
}

std::vector<std::string> ImageSubscriber::listImageTopics(const rclcpp::Node::SharedPtr & node)
{
  std::vector<std::string> topics;
  for (const auto & entry : node->get_topic_names_and_types()) {
    const auto & types = entry.second;
    if (std::find(types.begin(), types.end(), "sensor_msgs/msg/Image") != types.end() ||
      std::find(types.begin(), types.end(), "sensor_msgs/msg/CompressedImage") != types.end())
    {
      topics.push_back(entry.first);
    }
  }
  return topics;
}

QString ImageSubscriber::formatBandwidth(double bytes_per_sec)
{
  constexpr double kMB = 1024.0 * 1024.0;
  if (bytes_per_sec >= kMB) {
    return QString("%1 MB/s").arg(bytes_per_sec / kMB, 0, 'f', 1);
  }
  return QString("%1 KB/s").arg(bytes_per_sec / 1024.0, 0, 'f', 1);
}

SubscribeResult ImageSubscriber::subscribe(
  const QString & topic_name,
  bool reliable,
  std::function<void(ImageMessage)> on_message)
{
  raw_sub_.reset();
  compressed_sub_.reset();
  reception_ = std::make_shared<Reception>();
  subscription_error_.clear();

  if (topic_name.isEmpty()) {
    resolved_topic_.clear();
    return {SubscribeStatus::Empty, {}};
  }

  try {
    resolved_topic_ = node_->get_node_topics_interface()->resolve_topic_name(topic_name.toStdString());
  } catch (const std::exception & e) {
    subscription_error_ = QString("Subscription failed: ") + e.what();
    return {SubscribeStatus::Error, subscription_error_};
  }

  const bool name_suggests_compressed =
    topic_name.endsWith("/compressed") || topic_name.endsWith("/compressedDepth");
  const auto publisher_type = publisherIsCompressed(node_, resolved_topic_, name_suggests_compressed);
  if (!publisher_type) {
    return {SubscribeStatus::WaitingForPublisher, {}};
  }

  subscribed_compressed_ = *publisher_type;
  auto state = reception_;
  rclcpp::SubscriptionOptions options;
  options.event_callbacks.incompatible_qos_callback =
    [state](rclcpp::QOSRequestedIncompatibleQoSInfo &) {
      std::lock_guard<std::mutex> lock(state->mutex);
      state->qos_error = true;
    };

  auto receive = [state, cb = std::move(on_message)](auto message) {
    const auto now = std::chrono::steady_clock::now();
    {
      std::lock_guard<std::mutex> lock(state->mutex);
      if (state->last_received.time_since_epoch().count() != 0) {
        const double interval = std::chrono::duration<double>(now - state->last_received).count();
        if (interval > 0) {
          const double rate = static_cast<double>(message->data.size()) / interval;
          state->hz = state->hz == 0 ? 1.0 / interval : 0.8 * state->hz + 0.2 / interval;
          state->bytes_per_sec = state->bytes_per_sec == 0 ? rate : 0.8 * state->bytes_per_sec + 0.2 * rate;
        }
      }
      state->last_received = now;
      state->pending = ImageMessage(message);
      state->qos_error = false;
    }
    if (cb) {cb(ImageMessage(message));}
  };

  auto qos = rclcpp::QoS(rclcpp::KeepLast(1));
  if (reliable) {qos.reliable();} else {qos.best_effort();}

  try {
    if (subscribed_compressed_) {
      compressed_sub_ = node_->create_subscription<sensor_msgs::msg::CompressedImage>(
        topic_name.toStdString(), qos,
        [receive](sensor_msgs::msg::CompressedImage::ConstSharedPtr message) {receive(message);},
        options);
    } else {
      raw_sub_ = node_->create_subscription<sensor_msgs::msg::Image>(
        topic_name.toStdString(), qos,
        [receive](sensor_msgs::msg::Image::ConstSharedPtr message) {receive(message);},
        options);
    }
    return {SubscribeStatus::Subscribed, {}};
  } catch (const std::exception & e) {
    subscription_error_ = QString("Subscription failed: ") + e.what();
    return {SubscribeStatus::Error, subscription_error_};
  }
}

void ImageSubscriber::unsubscribe()
{
  raw_sub_.reset();
  compressed_sub_.reset();
  reception_.reset();
}

bool ImageSubscriber::pollPublisherChanged()
{
  if (resolved_topic_.empty()) {return false;}
  const auto now = std::chrono::steady_clock::now();
  if (now - last_graph_check_ < std::chrono::seconds(1)) {return false;}
  last_graph_check_ = now;
  const auto actual = publisherIsCompressed(node_, resolved_topic_, subscribed_compressed_);
  return actual && ((!raw_sub_ && !compressed_sub_) || *actual != subscribed_compressed_);
}

StreamStats ImageSubscriber::stats() const
{
  StreamStats out;
  auto state = reception_;
  if (!state) {return out;}
  std::chrono::steady_clock::time_point last;
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    last = state->last_received;
    out.hz = state->hz;
    out.bytes_per_sec = state->bytes_per_sec;
    out.qos_error = state->qos_error;
  }
  if (last.time_since_epoch().count() != 0) {
    out.has_received = true;
    out.elapsed_sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - last).count();
  }
  return out;
}

std::optional<ImageMessage> ImageSubscriber::takePending()
{
  auto state = reception_;
  if (!state) {return std::nullopt;}
  std::lock_guard<std::mutex> lock(state->mutex);
  if (!state->pending) {return std::nullopt;}
  std::optional<ImageMessage> latest = std::move(state->pending);
  state->pending.reset();
  return latest;
}
}
