#include "benchmark_overlay.h"

#include <algorithm>
#include <numeric>
#include <sys/resource.h>
#include <QFontDatabase>
#include <QFontMetrics>
#include <QObject>
#include <QPainter>
#include <QStringList>
#include <QVariant>

namespace arc_rqt_plugins
{
double cpuSeconds(int who)
{
  rusage usage{};
  if (getrusage(who, &usage) != 0) {return 0.0;}
  return static_cast<double>(usage.ru_utime.tv_sec + usage.ru_stime.tv_sec) +
    static_cast<double>(usage.ru_utime.tv_usec + usage.ru_stime.tv_usec) * 1e-6;
}

BenchmarkOverlay::BenchmarkOverlay(QObject * property_target, std::function<void()> request_repaint)
: property_target_(property_target),
  request_repaint_(std::move(request_repaint)),
  fps_timer_(property_target)
{
  fps_timer_.setInterval(1000);
  QObject::connect(&fps_timer_, &QTimer::timeout, property_target_, [this]() {updateFps();});
}

void BenchmarkOverlay::setEnabled(bool enabled)
{
  enabled_ = enabled;
  reset();
}

void BenchmarkOverlay::reset()
{
  armed_ = false;
  pending_render_ms_ = 0.0;
  samples_.clear();
  min_ms_ = 0.0;
  max_ms_ = 0.0;
  avg_ms_ = 0.0;
  fps_frame_count_ = 0;
  fps_ = 0.0;
  cpu_pct_ = 0.0;
  ui_cpu_pct_ = 0.0;
  work_cpu_pct_ = 0.0;
  ros_cpu_pct_ = 0.0;
  fps_window_start_ = std::chrono::steady_clock::now();
  last_proc_cpu_s_ = cpuSeconds(RUSAGE_SELF);
#ifdef RUSAGE_THREAD
  last_ui_cpu_s_ = cpuSeconds(RUSAGE_THREAD);
#endif
  last_work_cpu_s_ = workerCpuSeconds ? workerCpuSeconds() : 0.0;
  if (enabled_) {
    fps_timer_.start();
  } else {
    fps_timer_.stop();
  }
  updateProperties();
  if (enabled_ && request_repaint_) {request_repaint_();}
}

void BenchmarkOverlay::arm(double render_ms)
{
  if (!enabled_) {return;}
  pending_render_ms_ = render_ms;
  armed_ = true;
}

void BenchmarkOverlay::onPainted(double paint_ms)
{
  if (!armed_) {return;}
  armed_ = false;
  recordSample(pending_render_ms_ + paint_ms);
}

void BenchmarkOverlay::recordSample(double total_ms)
{
  ++fps_frame_count_;
  if (samples_.size() >= kWindow) {
    samples_.pop_front();
  }
  samples_.push_back(total_ms);
  const auto [min_it, max_it] = std::minmax_element(samples_.begin(), samples_.end());
  const double sum = std::accumulate(samples_.begin(), samples_.end(), 0.0);
  min_ms_ = *min_it;
  max_ms_ = *max_it;
  avg_ms_ = sum / static_cast<double>(samples_.size());
  updateProperties();
}

void BenchmarkOverlay::updateFps()
{
  const auto now = std::chrono::steady_clock::now();
  const double elapsed = std::chrono::duration<double>(now - fps_window_start_).count();
  const double proc_cpu_s = cpuSeconds(RUSAGE_SELF);
#ifdef RUSAGE_THREAD
  const double ui_cpu_s = cpuSeconds(RUSAGE_THREAD);
#else
  const double ui_cpu_s = 0.0;
#endif
  const double work_cpu_s = workerCpuSeconds ? workerCpuSeconds() : 0.0;
  if (elapsed > 0.0) {
    fps_ = static_cast<double>(fps_frame_count_) / elapsed;
    cpu_pct_ = std::max(0.0, (proc_cpu_s - last_proc_cpu_s_) / elapsed * 100.0);
    ui_cpu_pct_ = std::max(0.0, (ui_cpu_s - last_ui_cpu_s_) / elapsed * 100.0);
    work_cpu_pct_ = std::max(0.0, (work_cpu_s - last_work_cpu_s_) / elapsed * 100.0);
    ros_cpu_pct_ = std::max(0.0, cpu_pct_ - ui_cpu_pct_ - work_cpu_pct_);
  } else {
    fps_ = 0.0;
    cpu_pct_ = 0.0;
    ui_cpu_pct_ = 0.0;
    work_cpu_pct_ = 0.0;
    ros_cpu_pct_ = 0.0;
  }
  fps_frame_count_ = 0;
  fps_window_start_ = now;
  last_proc_cpu_s_ = proc_cpu_s;
  last_ui_cpu_s_ = ui_cpu_s;
  last_work_cpu_s_ = work_cpu_s;
  updateProperties();
  if (request_repaint_) {request_repaint_();}
}

void BenchmarkOverlay::updateProperties()
{
  if (!property_target_) {return;}
  property_target_->setProperty("benchmark_count", static_cast<int>(samples_.size()));
  property_target_->setProperty("benchmark_fps", fps_);
  property_target_->setProperty("benchmark_cpu_pct", cpu_pct_);
  property_target_->setProperty("benchmark_ui_cpu_pct", ui_cpu_pct_);
  property_target_->setProperty("benchmark_work_cpu_pct", work_cpu_pct_);
  property_target_->setProperty("benchmark_ros_cpu_pct", ros_cpu_pct_);
  property_target_->setProperty("benchmark_min_ms", min_ms_);
  property_target_->setProperty("benchmark_max_ms", max_ms_);
  property_target_->setProperty("benchmark_avg_ms", avg_ms_);
}

void BenchmarkOverlay::draw(QPaintDevice * device) const
{
  if (!device) {return;}
  QPainter painter(device);
  painter.setRenderHint(QPainter::Antialiasing, true);
  QFont font = QFontDatabase::systemFont(QFontDatabase::FixedFont);
  font.setPixelSize(12);
  painter.setFont(font);

  QStringList lines;
  lines << QString("Benchmark (%1/%2)")
    .arg(static_cast<int>(samples_.size()))
    .arg(static_cast<int>(kWindow));
  lines << QString("fps     : %1 Hz").arg(fps_, 6, 'f', 1);
  lines << QString("cpu     : %1 % / core").arg(cpu_pct_, 6, 'f', 1);
  lines << QString("  (ui %1% + work %2% + ros %3%)")
    .arg(ui_cpu_pct_, 0, 'f', 1)
    .arg(work_cpu_pct_, 0, 'f', 1)
    .arg(ros_cpu_pct_, 0, 'f', 1);
  if (samples_.empty()) {
    lines << QStringLiteral("Waiting for frames...");
  } else {
    lines << QString("min     : %1 ms").arg(min_ms_, 6, 'f', 2);
    lines << QString("avg     : %1 ms").arg(avg_ms_, 6, 'f', 2);
    lines << QString("max     : %1 ms").arg(max_ms_, 6, 'f', 2);
  }

  const QFontMetrics fm(font);
  int max_width = 0;
  for (const QString & line : lines) {
    max_width = std::max(max_width, fm.horizontalAdvance(line));
  }
  const int line_height = fm.height();
  const int pad_x = 10;
  const int pad_y = 8;
  const int margin = 10;
  const int line_count = static_cast<int>(lines.size());
  const QRect box(
    margin, margin,
    max_width + pad_x * 2,
    line_height * line_count + pad_y * 2);

  painter.setPen(QPen(QColor(255, 255, 255, 56), 1));
  painter.setBrush(QColor(18, 20, 24, 204));
  painter.drawRoundedRect(box, 6, 6);

  painter.setPen(QColor(240, 244, 248));
  for (int i = 0; i < line_count; ++i) {
    const QRect row(
      box.left() + pad_x,
      box.top() + pad_y + i * line_height,
      max_width,
      line_height);
    painter.drawText(row, Qt::AlignLeft | Qt::AlignVCenter, lines[i]);
  }
}
}
