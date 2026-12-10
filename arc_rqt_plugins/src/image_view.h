#pragma once

#include "image_processor.h"
#include <rqt_gui_cpp/plugin.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <optional>
#include <thread>
#include <variant>
#include <QString>

class QCheckBox;
class QComboBox;
class QLabel;
class QPushButton;
class QTimer;
class QWidget;

namespace arc_rqt_plugins
{
class ImageCanvas;
class LegendWidget;
class ImageView : public rqt_gui_cpp::Plugin
{
public:
  ImageView();
  ~ImageView() override;
  void initPlugin(qt_gui_cpp::PluginContext & context) override;
  void shutdownPlugin() override;
  void saveSettings(qt_gui_cpp::Settings &, qt_gui_cpp::Settings & settings) const override;
  void restoreSettings(const qt_gui_cpp::Settings &, const qt_gui_cpp::Settings & settings) override;
private:
  using Message = std::variant<sensor_msgs::msg::Image::ConstSharedPtr,
    sensor_msgs::msg::CompressedImage::ConstSharedPtr>;
  struct ReadyFrame
  {
    Message message;
    ImageResult result;
    uint64_t generation = 0;
    double process_ms = 0.0;
  };
  struct Pipeline
  {
    std::mutex mutex;
    std::condition_variable cv;
    bool stop = false;
    bool paused = false;
    uint64_t generation = 0;
    Settings settings;
    int rotation = 0;
    std::optional<Message> job;
    uint64_t job_generation = 0;
    std::optional<ReadyFrame> ready;
    std::atomic<bool> present_scheduled{false};
    std::atomic<double> worker_cpu_s{0.0};
  };
  void refreshTopics();
  void changeTopic();
  void subscribe();
  void workerLoop(const std::shared_ptr<Pipeline> & pipeline);
  void presentReady();
  void syncPipelineSettings(bool drop_ready = true);
  void tick();
  void updateStatus();
  void render();
  void applyResult();
  void saveImage();
  void setPaused(bool paused);
  void showPixel(int x, int y);
  QImage snapshot() const;
  struct Reception
  {
    std::mutex mutex;
    std::optional<Message> pending;
    std::chrono::steady_clock::time_point last_received{};
    double hz = 0;
    double bytes_per_sec = 0;
    bool qos_error = false;
  };

  QWidget * widget_ = nullptr;
  ImageCanvas * canvas_ = nullptr;
  QComboBox * topic_ = nullptr;
  QComboBox * qos_ = nullptr;
  QComboBox * mode_ = nullptr;
  QCheckBox * automatic_ = nullptr;
  QPushButton * pause_ = nullptr;
  QPushButton * settings_toggle_ = nullptr;
  QWidget * settings_panel_ = nullptr;
  QWidget * numeric_controls_ = nullptr;
  QLabel * status_ = nullptr;
  QLabel * pixel_ = nullptr;
  LegendWidget * legend_ = nullptr;
  QTimer * timer_ = nullptr;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr raw_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr compressed_sub_;
  std::shared_ptr<Reception> reception_;
  std::shared_ptr<Pipeline> pipeline_;
  std::thread worker_;
  std::optional<Message> displayed_;
  bool subscribed_compressed_ = false;
  bool paused_ = false;
  bool manual_initialized_ = false;
  bool benchmark_enabled_ = false;
  bool has_displayed_status_ = false;
  int rotation_ = 0;
  Settings settings_;
  ImageResult result_;
  QString topic_name_;
  QString subscription_error_;
  std::string resolved_topic_;
  std::chrono::steady_clock::time_point last_graph_check_{};
};
}
