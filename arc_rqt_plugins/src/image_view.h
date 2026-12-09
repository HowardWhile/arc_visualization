#pragma once

#include "image_processor.h"
#include <rqt_gui_cpp/plugin.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <chrono>
#include <mutex>
#include <optional>
#include <variant>
#include <QString>

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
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
  void initPlugin(qt_gui_cpp::PluginContext & context) override;
  void shutdownPlugin() override;
  void saveSettings(qt_gui_cpp::Settings &, qt_gui_cpp::Settings & settings) const override;
  void restoreSettings(const qt_gui_cpp::Settings &, const qt_gui_cpp::Settings & settings) override;
private:
  using Message = std::variant<sensor_msgs::msg::Image::ConstSharedPtr,
    sensor_msgs::msg::CompressedImage::ConstSharedPtr>;
  void refreshTopics();
  void changeTopic();
  void subscribe();
  void tick();
  void render();
  void updateRange();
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
  QDoubleSpinBox * minimum_ = nullptr;
  QDoubleSpinBox * maximum_ = nullptr;
  QPushButton * pause_ = nullptr;
  QPushButton * settings_toggle_ = nullptr;
  QWidget * settings_panel_ = nullptr;
  QLabel * status_ = nullptr;
  QLabel * pixel_ = nullptr;
  LegendWidget * legend_ = nullptr;
  QTimer * timer_ = nullptr;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr raw_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr compressed_sub_;
  std::shared_ptr<Reception> reception_;
  std::optional<Message> displayed_;
  bool subscribed_compressed_ = false;
  bool paused_ = false;
  bool manual_initialized_ = false;
  bool invalid_range_ = false;
  Settings settings_;
  ImageResult result_;
  QString topic_name_;
  QString subscription_error_;
  std::string resolved_topic_;
  std::chrono::steady_clock::time_point last_graph_check_{};
};
}
