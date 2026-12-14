#pragma once

#include "lib/image_processor.h"
#if __has_include(<rqt_gui_cpp/plugin.hpp>)
#include <rqt_gui_cpp/plugin.hpp>
#else
#include <rqt_gui_cpp/plugin.h>
#endif
#include <memory>
#include <optional>
#include <QString>

class QComboBox;
class QLabel;
class QPushButton;
class QTimer;
class QWidget;

namespace arc_rqt_plugins
{
class FramePipeline;
class ImageCanvas;
class ImageSubscriber;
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
  void refreshTopics();
  void changeTopic();
  void subscribe();
  void presentReady();
  void syncPipelineSettings(bool drop_ready = true);
  void tick();
  void updateStatus();
  void render();
  void applyResult();
  void copyImage();
  void saveImage();
  void rotateClockwise();
  void setPaused(bool paused);
  void showPixel(int x, int y);
  void updateSettingsIndicator();
  void updateCanvasOverlay();
  QImage snapshot() const;

  QWidget * widget_ = nullptr;
  ImageCanvas * canvas_ = nullptr;
  QComboBox * topic_ = nullptr;
  QComboBox * qos_ = nullptr;
  QPushButton * rotate_ = nullptr;
  QPushButton * mode_ = nullptr;
  QPushButton * automatic_ = nullptr;
  QPushButton * pause_ = nullptr;
  QPushButton * settings_toggle_ = nullptr;
  QWidget * settings_panel_ = nullptr;
  QWidget * numeric_controls_ = nullptr;
  QLabel * status_ = nullptr;
  QLabel * pixel_ = nullptr;
  QLabel * zoom_ = nullptr;
  LegendWidget * legend_ = nullptr;
  QTimer * timer_ = nullptr;

  std::unique_ptr<ImageSubscriber> subscriber_;
  std::shared_ptr<FramePipeline> pipeline_;
  std::optional<ImageMessage> displayed_;
  bool paused_ = false;
  bool manual_initialized_ = false;
  bool benchmark_enabled_ = false;
  bool has_displayed_status_ = false;
  int rotation_ = 0;
  Settings settings_;
  ImageResult result_;
  QString topic_name_;
};
}
