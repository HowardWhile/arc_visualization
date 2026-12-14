#pragma once

#include <chrono>
#include <deque>
#include <functional>
#include <QTimer>

class QObject;
class QPaintDevice;

namespace arc_rqt_plugins
{
double cpuSeconds(int who);

class BenchmarkOverlay
{
public:
  BenchmarkOverlay(QObject * property_target, std::function<void()> request_repaint);

  void setEnabled(bool enabled);
  bool isEnabled() const {return enabled_;}
  void reset();
  void arm(double render_ms);
  void onPainted(double paint_ms);
  void draw(QPaintDevice * device) const;

  std::function<double()> workerCpuSeconds;

private:
  void recordSample(double total_ms);
  void updateFps();
  void updateProperties();

  static constexpr size_t kWindow = 100;
  QObject * property_target_ = nullptr;
  std::function<void()> request_repaint_;
  QTimer fps_timer_;
  bool enabled_ = false;
  bool armed_ = false;
  double pending_render_ms_ = 0.0;
  std::deque<double> samples_;
  int fps_frame_count_ = 0;
  std::chrono::steady_clock::time_point fps_window_start_{};
  double last_proc_cpu_s_ = 0.0;
  double last_ui_cpu_s_ = 0.0;
  double last_work_cpu_s_ = 0.0;
  double fps_ = 0.0;
  double cpu_pct_ = 0.0;
  double ui_cpu_pct_ = 0.0;
  double work_cpu_pct_ = 0.0;
  double ros_cpu_pct_ = 0.0;
  double min_ms_ = 0.0;
  double max_ms_ = 0.0;
  double avg_ms_ = 0.0;
};
}
