#include "image_view.h"

#include <algorithm>
#include <cmath>
#include <deque>
#include <functional>
#include <limits>
#include <numeric>
#include <sys/resource.h>
#include <QAbstractItemView>
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDateTime>
#include <QFileDialog>
#include <QFontDatabase>
#include <QFrame>
#include <QGraphicsPixmapItem>
#include <QGraphicsScene>
#include <QGraphicsView>
#include <QHBoxLayout>
#include <QIcon>
#include <QLabel>
#include <QLineEdit>
#include <QMouseEvent>
#include <QPainter>
#include <QPalette>
#include <QPushButton>
#include <QRegularExpression>
#include <QSignalBlocker>
#include <QStyle>
#include <QStyleOptionFrame>
#include <QTimer>
#include <QTransform>
#include <QVBoxLayout>
#include <QWheelEvent>
#include <pluginlib/class_list_macros.hpp>

namespace arc_rqt_plugins
{
static double cpuSeconds(int who)
{
  rusage usage{};
  if (getrusage(who, &usage) != 0) {return 0.0;}
  return static_cast<double>(usage.ru_utime.tv_sec + usage.ru_stime.tv_sec) +
    static_cast<double>(usage.ru_utime.tv_usec + usage.ru_stime.tv_usec) * 1e-6;
}

static std::optional<bool> publisherIsCompressed(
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

class ImageCanvas : public QGraphicsView
{
public:
  explicit ImageCanvas(QWidget * parent = nullptr) : QGraphicsView(parent), scene_(this)
  {
    setScene(&scene_);
    item_ = scene_.addPixmap(QPixmap());
    setFrameShape(QFrame::NoFrame);
    setBackgroundBrush(QColor(30, 32, 36));
    setMouseTracking(true);
    setDragMode(QGraphicsView::ScrollHandDrag);
    setTransformationAnchor(QGraphicsView::NoAnchor);
    setMinimumSize(120, 100);
    zoom_timer_.setInterval(16);
    connect(&zoom_timer_, &QTimer::timeout, this, [this]() {stepZoom();});
    fps_timer_.setInterval(1000);
    connect(&fps_timer_, &QTimer::timeout, this, [this]() {updateBenchmarkFps();});
  }
  void setImage(const QImage & image, const cv::Mat & values = cv::Mat(), bool depth = false)
  {
    const bool changed = item_->pixmap().size() != image.size();
    image_ = image;
    values_ = values;
    depth_ = depth;
    item_->setPixmap(QPixmap::fromImage(image));
    scene_.setSceneRect(item_->boundingRect());
    if (changed) {fitImage();}
    updatePixel();
    viewport()->update();
  }
  bool isFitted() const {return fit_;}
  void fitImage(bool animate = false)
  {
    zoom_timer_.stop();
    setFitState(true);
    if (item_->pixmap().isNull()) {updatePixel(); return;}
    if (!animate) {
      fitInView(item_, Qt::KeepAspectRatio);
      updatePixel();
      return;
    }
    const double current = transform().m11();
    const double target = fitScale();
    if (current <= 0 || target <= 0) {
      fitInView(item_, Qt::KeepAspectRatio);
      updatePixel();
      return;
    }
    zoom_mode_ = ZoomMode::Fit;
    target_scale_ = target;
    target_center_ = item_->boundingRect().center();
    stepZoom();
    if (zoom_mode_ == ZoomMode::Fit) {
      zoom_timer_.start();
    }
  }
  void actualSize(bool animate = false)
  {
    zoom_timer_.stop();
    setFitState(false);
    if (item_->pixmap().isNull()) {updatePixel(); return;}
    if (!animate) {
      resetTransform();
      centerOn(item_->boundingRect().center());
      updatePixel();
      return;
    }
    const double current = transform().m11();
    if (current <= 0) {
      resetTransform();
      centerOn(item_->boundingRect().center());
      updatePixel();
      return;
    }
    zoom_mode_ = ZoomMode::Fit;
    target_scale_ = 1.0;
    target_center_ = item_->boundingRect().center();
    stepZoom();
    if (zoom_mode_ == ZoomMode::Fit) {
      zoom_timer_.start();
    }
  }
  void setBenchmarkEnabled(bool enabled)
  {
    benchmark_enabled_ = enabled;
    resetBenchmark();
  }
  void resetBenchmark()
  {
    benchmark_armed_ = false;
    pending_render_ms_ = 0.0;
    benchmark_samples_.clear();
    benchmark_min_ms_ = 0.0;
    benchmark_max_ms_ = 0.0;
    benchmark_avg_ms_ = 0.0;
    fps_frame_count_ = 0;
    benchmark_fps_ = 0.0;
    benchmark_cpu_pct_ = 0.0;
    benchmark_ui_cpu_pct_ = 0.0;
    benchmark_work_cpu_pct_ = 0.0;
    benchmark_ros_cpu_pct_ = 0.0;
    fps_window_start_ = std::chrono::steady_clock::now();
    last_proc_cpu_s_ = cpuSeconds(RUSAGE_SELF);
#ifdef RUSAGE_THREAD
    last_ui_cpu_s_ = cpuSeconds(RUSAGE_THREAD);
#endif
    last_work_cpu_s_ = workerCpuSeconds ? workerCpuSeconds() : 0.0;
    if (benchmark_enabled_) {
      fps_timer_.start();
    } else {
      fps_timer_.stop();
    }
    updateBenchmarkProperties();
    if (benchmark_enabled_) {viewport()->update();}
  }
  bool needsBenchmarkSample() const
  {
    return benchmark_enabled_;
  }
  void armBenchmark(double render_ms)
  {
    if (!benchmark_enabled_) {return;}
    pending_render_ms_ = render_ms;
    benchmark_armed_ = true;
  }
  std::function<void(int, int)> pixelChanged;
  std::function<void(bool)> fitStateChanged;
  std::function<double()> workerCpuSeconds;
protected:
  void paintEvent(QPaintEvent * event) override
  {
    if (!benchmark_enabled_) {
      QGraphicsView::paintEvent(event);
      return;
    }
    const auto t0 = std::chrono::steady_clock::now();
    QGraphicsView::paintEvent(event);
    if (benchmark_armed_) {
      const double paint_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
      benchmark_armed_ = false;
      recordBenchmarkSample(pending_render_ms_ + paint_ms);
    }
    drawBenchmarkOverlay();
  }
  void resizeEvent(QResizeEvent * event) override
  {
    QGraphicsView::resizeEvent(event);
    if (fit_) {fitImage();}
  }
  void wheelEvent(QWheelEvent * event) override
  {
    if (item_->pixmap().isNull() || event->angleDelta().y() == 0) {return;}
    const double current = transform().m11();
    if (current <= 0) {return;}
    const double min_scale = fitScale() * 0.9;
    const double max_scale = 150.0;
    const double base = (zoom_timer_.isActive() && zoom_mode_ == ZoomMode::Wheel) ? target_scale_ : current;
    const double steps = static_cast<double>(event->angleDelta().y()) / 120.0;
    zoom_mode_ = ZoomMode::Wheel;
    target_scale_ = std::clamp(base * std::pow(1.25, steps), min_scale, max_scale);
    zoom_viewport_pos_ = event->position();
    zoom_scene_pos_ = mapToScene(zoom_viewport_pos_.toPoint());
    if (std::abs(target_scale_ - current) / current < 1e-4) {
      zoom_timer_.stop();
      event->accept();
      return;
    }
    setFitState(false);
    stepZoom();
    if (std::abs(target_scale_ - transform().m11()) / std::max(transform().m11(), 1e-6) >= 0.002) {
      zoom_timer_.start();
    }
    event->accept();
  }
  void drawForeground(QPainter * painter, const QRectF & rect) override
  {
    const double cell = transform().m11();
    if (image_.isNull() || values_.empty() || cell < 12.0) {return;}
    const int x0 = std::max(0, static_cast<int>(std::floor(rect.left())));
    const int y0 = std::max(0, static_cast<int>(std::floor(rect.top())));
    const int x1 = std::min(values_.cols - 1, static_cast<int>(std::ceil(rect.right())));
    const int y1 = std::min(values_.rows - 1, static_cast<int>(std::ceil(rect.bottom())));
    if (x0 > x1 || y0 > y1) {return;}

    painter->save();
    painter->resetTransform();
    painter->setPen(QPen(QColor(128, 128, 128, 96), 1));
    const QPoint top_left = mapFromScene(QPointF(x0, y0));
    const QPoint bottom_right = mapFromScene(QPointF(x1 + 1, y1 + 1));
    for (int x = x0; x <= x1 + 1; ++x) {
      const int sx = mapFromScene(QPointF(x, y0)).x();
      painter->drawLine(sx, top_left.y(), sx, bottom_right.y());
    }
    for (int y = y0; y <= y1 + 1; ++y) {
      const int sy = mapFromScene(QPointF(x0, y)).y();
      painter->drawLine(top_left.x(), sy, bottom_right.x(), sy);
    }

    const int channels = values_.type() == CV_64F ? 1 : values_.channels();
    const double min_text_cell = channels >= 4 ? 56.0 : channels >= 3 ? 44.0 : 36.0;
    if (cell >= min_text_cell) {
      QFont font = painter->font();
      const int px = std::clamp(
        static_cast<int>(std::floor(cell / (static_cast<double>(channels) + 1.5))), 8, 12);
      font.setPixelSize(px);
      painter->setFont(font);
      for (int y = y0; y <= y1; ++y) {
        for (int x = x0; x <= x1; ++x) {
          const QString text = formatCellValue(x, y, cell);
          if (text.isEmpty()) {continue;}
          const int luma = qGray(image_.pixel(x, y));
          painter->setPen(luma > 135 ? QColor(15, 15, 15) : QColor(245, 245, 245));
          const QPoint p0 = mapFromScene(QPointF(x, y));
          const QPoint p1 = mapFromScene(QPointF(x + 1, y + 1));
          painter->drawText(QRect(p0, p1), Qt::AlignCenter, text);
        }
      }
    }
    painter->restore();
  }
  void mousePressEvent(QMouseEvent * event) override
  {
    if (event->button() == Qt::LeftButton && zoom_timer_.isActive() && zoom_mode_ == ZoomMode::Fit) {
      zoom_timer_.stop();
      setFitState(false);
    }
    QGraphicsView::mousePressEvent(event);
  }
  void mouseDoubleClickEvent(QMouseEvent * event) override
  {
    if (event->button() == Qt::MiddleButton) {
      fitImage(true);
      event->accept();
      return;
    }
    QGraphicsView::mouseDoubleClickEvent(event);
  }
  void mouseMoveEvent(QMouseEvent * event) override
  {
    mouse_position_ = event->pos();
    hovering_ = true;
    QGraphicsView::mouseMoveEvent(event);
    updatePixel();
  }
  void leaveEvent(QEvent * event) override
  {
    hovering_ = false;
    if (pixelChanged) {pixelChanged(-1, -1);}
    QGraphicsView::leaveEvent(event);
  }
private:
  enum class ZoomMode { Wheel, Fit };
  void stepZoom()
  {
    const double current = transform().m11();
    if (item_->pixmap().isNull() || current <= 0) {zoom_timer_.stop(); return;}
    if (zoom_mode_ == ZoomMode::Fit) {
      const QPointF cur_center = mapToScene(viewport()->rect().center());
      const double ratio = target_scale_ / current;
      const QPointF center_delta = target_center_ - cur_center;
      const double center_dist_px = std::hypot(center_delta.x(), center_delta.y()) * current;
      if (std::abs(ratio - 1.0) < 0.002 && center_dist_px < 0.5) {
        if (fit_) {
          fitInView(item_, Qt::KeepAspectRatio);
        } else {
          setTransform(QTransform::fromScale(target_scale_, target_scale_));
          centerOn(target_center_);
        }
        zoom_timer_.stop();
        zoom_mode_ = ZoomMode::Wheel;
        updatePixel();
        return;
      }
      const double step = std::pow(ratio, 0.25);
      scale(step, step);
      centerOn(cur_center + center_delta * 0.25);
      updatePixel();
      return;
    }
    const double ratio = target_scale_ / current;
    double step = ratio;
    if (std::abs(ratio - 1.0) < 0.002) {
      zoom_timer_.stop();
    } else {
      step = std::pow(ratio, 0.3);
    }
    scale(step, step);
    const double new_scale = transform().m11();
    if (new_scale > 0) {
      const QPointF viewport_center(viewport()->width() * 0.5, viewport()->height() * 0.5);
      centerOn(zoom_scene_pos_ - (zoom_viewport_pos_ - viewport_center) / new_scale);
    }
    updatePixel();
  }
  double fitScale() const
  {
    const QSizeF pix = item_->boundingRect().size();
    const QSizeF vp = viewport()->size();
    if (pix.width() <= 0 || pix.height() <= 0 || vp.width() <= 0 || vp.height() <= 0) {
      return 1.0;
    }
    return std::min(vp.width() / pix.width(), vp.height() / pix.height());
  }
  QString formatCellValue(int x, int y, double cell) const
  {
    if (values_.type() == CV_64F) {
      const double v = values_.at<double>(y, x);
      if (depth_) {
        if (!std::isfinite(v) || v <= 0) {return QStringLiteral("-");}
        return QString::number(v, 'f', cell >= 56.0 ? 3 : 2);
      }
      if (!std::isfinite(v)) {return QStringLiteral("nan");}
      return QString::number(v, 'g', 5);
    }
    if (values_.depth() == CV_8U || values_.depth() == CV_16U) {
      QStringList lines;
      const int count = values_.channels();
      for (int i = 0; i < count; ++i) {
        const int offset = x * count + i;
        const unsigned int v = values_.depth() == CV_8U ?
          values_.ptr<uint8_t>(y)[offset] : values_.ptr<uint16_t>(y)[offset];
        lines << QString::number(v);
      }
      return lines.join('\n');
    }
    return {};
  }
  void setFitState(bool fitted)
  {
    if (fit_ == fitted) {return;}
    fit_ = fitted;
    if (fitStateChanged) {fitStateChanged(fit_);}
  }
  void updatePixel()
  {
    if (!hovering_ || !pixelChanged) {return;}
    const QPointF p = item_->mapFromScene(mapToScene(mouse_position_));
    pixelChanged(static_cast<int>(std::floor(p.x())), static_cast<int>(std::floor(p.y())));
  }
  void recordBenchmarkSample(double total_ms)
  {
    ++fps_frame_count_;
    if (benchmark_samples_.size() >= kBenchmarkWindow) {
      benchmark_samples_.pop_front();
    }
    benchmark_samples_.push_back(total_ms);
    const auto [min_it, max_it] = std::minmax_element(
      benchmark_samples_.begin(), benchmark_samples_.end());
    const double sum = std::accumulate(
      benchmark_samples_.begin(), benchmark_samples_.end(), 0.0);
    benchmark_min_ms_ = *min_it;
    benchmark_max_ms_ = *max_it;
    benchmark_avg_ms_ = sum / static_cast<double>(benchmark_samples_.size());
    updateBenchmarkProperties();
  }
  void updateBenchmarkFps()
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
      benchmark_fps_ = static_cast<double>(fps_frame_count_) / elapsed;
      benchmark_cpu_pct_ = std::max(0.0, (proc_cpu_s - last_proc_cpu_s_) / elapsed * 100.0);
      benchmark_ui_cpu_pct_ = std::max(0.0, (ui_cpu_s - last_ui_cpu_s_) / elapsed * 100.0);
      benchmark_work_cpu_pct_ = std::max(0.0, (work_cpu_s - last_work_cpu_s_) / elapsed * 100.0);
      benchmark_ros_cpu_pct_ = std::max(
        0.0, benchmark_cpu_pct_ - benchmark_ui_cpu_pct_ - benchmark_work_cpu_pct_);
    } else {
      benchmark_fps_ = 0.0;
      benchmark_cpu_pct_ = 0.0;
      benchmark_ui_cpu_pct_ = 0.0;
      benchmark_work_cpu_pct_ = 0.0;
      benchmark_ros_cpu_pct_ = 0.0;
    }
    fps_frame_count_ = 0;
    fps_window_start_ = now;
    last_proc_cpu_s_ = proc_cpu_s;
    last_ui_cpu_s_ = ui_cpu_s;
    last_work_cpu_s_ = work_cpu_s;
    updateBenchmarkProperties();
    viewport()->update();
  }
  void updateBenchmarkProperties()
  {
    setProperty("benchmark_count", static_cast<int>(benchmark_samples_.size()));
    setProperty("benchmark_fps", benchmark_fps_);
    setProperty("benchmark_cpu_pct", benchmark_cpu_pct_);
    setProperty("benchmark_ui_cpu_pct", benchmark_ui_cpu_pct_);
    setProperty("benchmark_work_cpu_pct", benchmark_work_cpu_pct_);
    setProperty("benchmark_ros_cpu_pct", benchmark_ros_cpu_pct_);
    setProperty("benchmark_min_ms", benchmark_min_ms_);
    setProperty("benchmark_max_ms", benchmark_max_ms_);
    setProperty("benchmark_avg_ms", benchmark_avg_ms_);
  }
  void drawBenchmarkOverlay()
  {
    QPainter painter(viewport());
    painter.setRenderHint(QPainter::Antialiasing, true);
    QFont font = QFontDatabase::systemFont(QFontDatabase::FixedFont);
    font.setPixelSize(12);
    painter.setFont(font);

    QStringList lines;
    lines << QString("Benchmark (%1/%2)")
      .arg(static_cast<int>(benchmark_samples_.size()))
      .arg(static_cast<int>(kBenchmarkWindow));
    lines << QString("fps     : %1 Hz").arg(benchmark_fps_, 6, 'f', 1);
    lines << QString("cpu     : %1 % / core").arg(benchmark_cpu_pct_, 6, 'f', 1);
    lines << QString("  (ui %1% + work %2% + ros %3%)")
      .arg(benchmark_ui_cpu_pct_, 0, 'f', 1)
      .arg(benchmark_work_cpu_pct_, 0, 'f', 1)
      .arg(benchmark_ros_cpu_pct_, 0, 'f', 1);
    if (benchmark_samples_.empty()) {
      lines << QStringLiteral("Waiting for frames...");
    } else {
      lines << QString("min     : %1 ms").arg(benchmark_min_ms_, 6, 'f', 2);
      lines << QString("avg     : %1 ms").arg(benchmark_avg_ms_, 6, 'f', 2);
      lines << QString("max     : %1 ms").arg(benchmark_max_ms_, 6, 'f', 2);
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
    const QRect box(
      margin, margin,
      max_width + pad_x * 2,
      line_height * lines.size() + pad_y * 2);

    painter.setPen(QPen(QColor(255, 255, 255, 56), 1));
    painter.setBrush(QColor(18, 20, 24, 204));
    painter.drawRoundedRect(box, 6, 6);

    painter.setPen(QColor(240, 244, 248));
    for (int i = 0; i < lines.size(); ++i) {
      const QRect row(
        box.left() + pad_x,
        box.top() + pad_y + i * line_height,
        max_width,
        line_height);
      painter.drawText(row, Qt::AlignLeft | Qt::AlignVCenter, lines[i]);
    }
  }
  static constexpr size_t kBenchmarkWindow = 100;
  QGraphicsScene scene_;
  QGraphicsPixmapItem * item_;
  QTimer zoom_timer_;
  QTimer fps_timer_;
  ZoomMode zoom_mode_ = ZoomMode::Wheel;
  double target_scale_ = 1.0;
  QPointF target_center_;
  QPointF zoom_viewport_pos_;
  QPointF zoom_scene_pos_;
  QImage image_;
  cv::Mat values_;
  bool depth_ = false;
  bool fit_ = true;
  bool hovering_ = false;
  bool benchmark_enabled_ = false;
  bool benchmark_armed_ = false;
  double pending_render_ms_ = 0.0;
  std::deque<double> benchmark_samples_;
  int fps_frame_count_ = 0;
  std::chrono::steady_clock::time_point fps_window_start_{};
  double last_proc_cpu_s_ = 0.0;
  double last_ui_cpu_s_ = 0.0;
  double last_work_cpu_s_ = 0.0;
  double benchmark_fps_ = 0.0;
  double benchmark_cpu_pct_ = 0.0;
  double benchmark_ui_cpu_pct_ = 0.0;
  double benchmark_work_cpu_pct_ = 0.0;
  double benchmark_ros_cpu_pct_ = 0.0;
  double benchmark_min_ms_ = 0.0;
  double benchmark_max_ms_ = 0.0;
  double benchmark_avg_ms_ = 0.0;
  QPoint mouse_position_;
};

static bool hasLegend(const ImageResult & result)
{
  return !result.image.isNull() && (result.depth || result.values.type() == CV_64F);
}

static QColor legendColor(bool depth, int level)
{
  return depth ? depthColor(level) : QColor(level, level, level);
}

static QString legendValueText(const ImageResult & result, double value)
{
  if (result.depth) {
    return QString::number(value, 'f', 2) + " m";
  }
  return QString::number(std::lround(value));
}

// Depth uses red (near) to blue (far); numeric grayscale uses black (min) to white (max).
static QImage legendImage(const ImageResult & result, int height, int width = 125)
{
  height = std::max(height, 80);
  QImage image(width, height, QImage::Format_RGB888);
  image.fill(Qt::white);
  QPainter painter(&image);
  painter.setPen(Qt::black);
  if (!result.valid) {
    painter.drawText(image.rect().adjusted(4, 4, -4, -4), Qt::AlignCenter | Qt::TextWordWrap,
      result.depth ? QStringLiteral("No valid\ndepth values") : QStringLiteral("No valid\nvalues"));
    return image;
  }
  const int top = 20;
  const int bottom = height - 20;
  for (int y = top; y <= bottom; ++y) {
    const double t = static_cast<double>(bottom - y) / static_cast<double>(bottom - top);
    const int level = result.minimum == result.maximum ? 128 : static_cast<int>(std::lround(t * 255));
    painter.setPen(legendColor(result.depth, level));
    painter.drawLine(5, y, 25, y);
  }
  painter.setPen(Qt::black);
  if (result.minimum == result.maximum) {
    painter.drawText(QRect(30, height / 2 - 12, width - 30, 24), Qt::AlignVCenter,
      legendValueText(result, result.minimum));
  } else {
    painter.drawText(QRect(30, 0, width - 30, 35), Qt::AlignVCenter,
      legendValueText(result, result.maximum));
    painter.drawText(QRect(30, height - 35, width - 30, 35), Qt::AlignVCenter,
      legendValueText(result, result.minimum));
  }
  return image;
}

class LegendWidget : public QWidget
{
public:
  explicit LegendWidget(QWidget * parent = nullptr) : QWidget(parent)
  {
    setFixedWidth(76);
    setMouseTracking(true);
    setToolTip("Drag handles to adjust range; middle-button double-click to reset range");
  }
  void resetTrack()
  {
    track_initialized_ = false;
    active_ = Handle::None;
    hover_ = Handle::None;
  }
  void setState(const ImageResult & result, const Settings & settings)
  {
    result_ = result;
    automatic_ = settings.automatic;
    range_min_ = automatic_ ? result.minimum : settings.minimum;
    range_max_ = automatic_ ? result.maximum : settings.maximum;
    setProperty("minimum", range_min_);
    setProperty("maximum", range_max_);
    if (active_ == Handle::None && result.valid) {
      updateTrack(result);
    }
    update();
  }
  std::function<void(double, double)> rangeChanged;
  std::function<void()> resetRange;
protected:
  void paintEvent(QPaintEvent *) override
  {
    QPainter painter(this);
    const QColor bg = palette().color(QPalette::Window);
    const QColor fg = palette().color(QPalette::WindowText);
    const QColor muted = palette().color(QPalette::Disabled, QPalette::WindowText);
    const QColor border = palette().color(QPalette::Mid);
    const QColor accent = palette().color(QPalette::Highlight);
    painter.fillRect(rect(), bg);
    painter.setPen(border);
    painter.drawLine(0, 0, 0, height());
    painter.setPen(fg);
    if (!result_.valid) {
      painter.drawText(rect().adjusted(6, 6, -6, -6), Qt::AlignCenter | Qt::TextWordWrap,
        result_.depth ? QStringLiteral("No valid\ndepth values") : QStringLiteral("No valid\nvalues"));
      return;
    }

    QFont small = painter.font();
    small.setPixelSize(9);
    painter.save();
    painter.setFont(small);
    painter.setPen(automatic_ ? muted : accent);
    painter.drawText(QRect(2, 2, width() - 4, 13), Qt::AlignCenter,
      automatic_ ? QStringLiteral("AUTO") : QStringLiteral("MANUAL"));
    painter.setPen(muted);
    painter.drawText(QRect(2, 16, width() - 4, 14), Qt::AlignCenter,
      QStringLiteral("↑ ") + legendValueText(result_, result_.data_maximum));
    painter.drawText(QRect(2, barBottom() + 3, width() - 4, 14), Qt::AlignCenter,
      QStringLiteral("↓ ") + legendValueText(result_, result_.data_minimum));
    painter.restore();

    const int top = barTop();
    const int bottom = barBottom();
    const int bar_left = 11;
    const int bar_width = 12;
    const int bar_right = bar_left + bar_width;
    const int y_min = valueToY(range_min_);
    const int y_max = valueToY(range_max_);

    for (int y = top; y <= bottom; ++y) {
      int level = 128;
      if (y <= y_max) {
        level = 255;
      } else if (y >= y_min) {
        level = 0;
      } else if (y_min > y_max) {
        const double t = static_cast<double>(y_min - y) / static_cast<double>(y_min - y_max);
        level = static_cast<int>(std::lround(t * 255.0));
      }
      painter.setPen(legendColor(result_.depth, level));
      painter.drawLine(bar_left, y, bar_right, y);
    }
    painter.setPen(border);
    painter.drawRect(bar_left, top, bar_width, bottom - top);

    auto drawHandle = [&](int y, Handle handle) {
      const bool highlighted = active_ == handle || hover_ == handle;
      const QColor color = highlighted ? accent : fg;
      painter.setPen(QPen(color, highlighted ? 2 : 1));
      painter.drawLine(bar_left, y, bar_right, y);
      QPolygon triangle;
      triangle << QPoint(bar_left - 1, y)
               << QPoint(bar_left - 7, y - 4)
               << QPoint(bar_left - 7, y + 4);
      painter.setBrush(color);
      painter.setPen(Qt::NoPen);
      painter.drawPolygon(triangle);
      painter.setBrush(Qt::NoBrush);
    };
    drawHandle(y_min, Handle::Min);
    drawHandle(y_max, Handle::Max);

    QFont value_font = painter.font();
    value_font.setPixelSize(10);
    painter.setFont(value_font);
    const int text_left = bar_right + 4;
    const int text_width = width() - text_left - 2;
    int label_y_min = y_min;
    int label_y_max = y_max;
    if (label_y_min - label_y_max < 14) {
      const int mid = (label_y_min + label_y_max) / 2;
      label_y_max = std::max(top, mid - 7);
      label_y_min = std::min(bottom, mid + 7);
    }
    painter.setPen(active_ == Handle::Min || hover_ == Handle::Min ? accent : fg);
    painter.drawText(QRect(text_left, label_y_min - 7, text_width, 14),
      Qt::AlignVCenter | Qt::AlignLeft, legendValueText(result_, range_min_));
    painter.setPen(active_ == Handle::Max || hover_ == Handle::Max ? accent : fg);
    painter.drawText(QRect(text_left, label_y_max - 7, text_width, 14),
      Qt::AlignVCenter | Qt::AlignLeft, legendValueText(result_, range_max_));
  }
  void mousePressEvent(QMouseEvent * event) override
  {
    if (event->button() != Qt::LeftButton || !result_.valid) {return;}
    const int y = event->pos().y();
    active_ = hitTest(y);
    if (active_ == Handle::None) {
      const int d_min = std::abs(y - valueToY(range_min_));
      const int d_max = std::abs(y - valueToY(range_max_));
      active_ = d_min <= d_max ? Handle::Min : Handle::Max;
    }
    dragTo(y);
    event->accept();
  }
  void mouseMoveEvent(QMouseEvent * event) override
  {
    if (!result_.valid) {return;}
    const int y = event->pos().y();
    if (active_ != Handle::None) {
      dragTo(y);
      event->accept();
      return;
    }
    const Handle hit = hitTest(y);
    if (hit != hover_) {
      hover_ = hit;
      setCursor(hover_ != Handle::None ? Qt::SizeVerCursor : Qt::ArrowCursor);
      update();
    }
  }
  void mouseReleaseEvent(QMouseEvent * event) override
  {
    if (event->button() == Qt::LeftButton && active_ != Handle::None) {
      active_ = Handle::None;
      update();
      event->accept();
    }
  }
  void mouseDoubleClickEvent(QMouseEvent * event) override
  {
    if (event->button() == Qt::MiddleButton && resetRange) {
      active_ = Handle::None;
      resetTrack();
      resetRange();
      event->accept();
    }
  }
  void leaveEvent(QEvent * event) override
  {
    if (hover_ != Handle::None) {
      hover_ = Handle::None;
      setCursor(Qt::ArrowCursor);
      update();
    }
    QWidget::leaveEvent(event);
  }
private:
  enum class Handle { None, Min, Max };
  int barTop() const {return 34;}
  int barBottom() const {return std::max(height() - 20, barTop() + 40);}
  void updateTrack(const ImageResult & result)
  {
    if (automatic_) {
      const double base_min = result.minimum;
      const double base_max = result.maximum;
      const double span = std::max(base_max - base_min, result.depth ? 1.0 : 10.0);
      const double margin = span * 0.15;
      track_min_ = result.depth ? std::max(0.0, base_min - margin) : base_min - margin;
      track_max_ = base_max + margin;
      if (track_max_ <= track_min_) {track_max_ = track_min_ + 1.0;}
      track_initialized_ = true;
      return;
    }
    if (!track_initialized_ || range_min_ < track_min_ || range_max_ > track_max_) {
      double base_min = range_min_;
      double base_max = range_max_;
      if (result.valid) {
        base_min = std::min(base_min, result.data_minimum);
        base_max = std::max(base_max, result.data_maximum);
      }
      const double span = std::max(base_max - base_min, result.depth ? 1.0 : 10.0);
      const double margin = span * 0.15;
      track_min_ = result.depth ? std::max(0.0, base_min - margin) : base_min - margin;
      track_max_ = base_max + margin;
      if (track_max_ <= track_min_) {track_max_ = track_min_ + 1.0;}
      track_initialized_ = true;
    }
  }
  int valueToY(double value) const
  {
    const int top = barTop();
    const int bottom = barBottom();
    if (track_max_ <= track_min_) {return (top + bottom) / 2;}
    const double t = std::clamp((value - track_min_) / (track_max_ - track_min_), 0.0, 1.0);
    return bottom - static_cast<int>(std::lround(t * static_cast<double>(bottom - top)));
  }
  double yToValue(int y) const
  {
    const int top = barTop();
    const int bottom = barBottom();
    const double t = std::clamp(
      static_cast<double>(bottom - y) / static_cast<double>(bottom - top), 0.0, 1.0);
    return track_min_ + t * (track_max_ - track_min_);
  }
  Handle hitTest(int y) const
  {
    const int d_min = std::abs(y - valueToY(range_min_));
    const int d_max = std::abs(y - valueToY(range_max_));
    if (std::min(d_min, d_max) > 10) {return Handle::None;}
    return d_min <= d_max ? Handle::Min : Handle::Max;
  }
  void dragTo(int y)
  {
    if (!track_initialized_) {updateTrack(result_);}
    const double min_gap = std::max((track_max_ - track_min_) * 0.01, result_.depth ? 0.01 : 1.0);
    const double v = yToValue(y);
    if (active_ == Handle::Min) {
      range_min_ = std::clamp(v, track_min_, range_max_ - min_gap);
    } else if (active_ == Handle::Max) {
      range_max_ = std::clamp(v, range_min_ + min_gap, track_max_);
    }
    automatic_ = false;
    setProperty("minimum", range_min_);
    setProperty("maximum", range_max_);
    if (rangeChanged) {rangeChanged(range_min_, range_max_);}
    update();
  }
  ImageResult result_;
  bool automatic_ = true;
  bool track_initialized_ = false;
  double track_min_ = 0.0;
  double track_max_ = 10.0;
  double range_min_ = 0.0;
  double range_max_ = 10.0;
  Handle active_ = Handle::None;
  Handle hover_ = Handle::None;
};

class ElidingLineEdit : public QLineEdit
{
public:
  using QLineEdit::QLineEdit;
protected:
  void paintEvent(QPaintEvent * event) override
  {
    if (hasFocus() || text().isEmpty()) {
      QLineEdit::paintEvent(event);
      return;
    }
    QStyleOptionFrame option;
    initStyleOption(&option);
    QRect content = style()->subElementRect(QStyle::SE_LineEditContents, &option, this);
    const QMargins margins = textMargins();
    content.adjust(margins.left() + 2, margins.top(), -margins.right() - 2, -margins.bottom());
    if (fontMetrics().horizontalAdvance(text()) <= content.width()) {
      QLineEdit::paintEvent(event);
      return;
    }
    QPainter painter(this);
    style()->drawPrimitive(QStyle::PE_PanelLineEdit, &option, &painter, this);
    painter.setPen(palette().color(isEnabled() ? QPalette::Active : QPalette::Disabled, QPalette::Text));
    const QString elided = fontMetrics().elidedText(text(), Qt::ElideMiddle, content.width());
    painter.drawText(content, Qt::AlignLeft | Qt::AlignVCenter, elided);
  }
};

static void updateTopicTooltip(QComboBox * combo, const QString & topic)
{
  const QString tip = topic.isEmpty() ?
    QStringLiteral("Image topic (select or enter and press Enter)") :
    QStringLiteral("Image topic: ") + topic;
  combo->setToolTip(tip);
  if (combo->lineEdit()) {combo->lineEdit()->setToolTip(tip);}
}

static void updatePauseButton(QPushButton * button, bool paused)
{
  button->setIcon(paused ?
    QIcon::fromTheme("media-playback-start", button->style()->standardIcon(QStyle::SP_MediaPlay)) :
    QIcon::fromTheme("media-playback-pause", button->style()->standardIcon(QStyle::SP_MediaPause)));
  button->setToolTip(paused ? "Paused — click to resume" : "Live — click to pause");
}

static void setStatusText(QLabel * label, const QString & text)
{
  if (label->text() == text) {return;}
  if (label->hasSelectedText() ||
    (QApplication::mouseButtons() != Qt::NoButton && label->underMouse()))
  {
    return;
  }
  label->setText(text);
}

static QString formatBandwidth(double bytes_per_sec)
{
  constexpr double kMB = 1024.0 * 1024.0;
  if (bytes_per_sec >= kMB) {
    return QString("%1 MB/s").arg(bytes_per_sec / kMB, 0, 'f', 1);
  }
  return QString("%1 KB/s").arg(bytes_per_sec / 1024.0, 0, 'f', 1);
}

static ImageResult processFrame(
  const std::variant<sensor_msgs::msg::Image::ConstSharedPtr,
    sensor_msgs::msg::CompressedImage::ConstSharedPtr> & message,
  const Settings & settings,
  int rotation)
{
  ImageResult result = std::visit(
    [&settings](const auto & msg) {return process(*msg, settings);}, message);
  if (rotation != 0 && !result.image.isNull()) {
    result.image = result.image.transformed(QTransform().rotate(rotation));
    if (!result.values.empty()) {
      cv::Mat rotated;
      const int code = rotation == 90 ? cv::ROTATE_90_CLOCKWISE :
        rotation == 180 ? cv::ROTATE_180 : cv::ROTATE_90_COUNTERCLOCKWISE;
      cv::rotate(result.values, rotated, code);
      result.values = std::move(rotated);
    }
  }
  return result;
}

ImageView::ImageView() {setObjectName("arc_image_view");}

ImageView::~ImageView() {shutdownPlugin();}

void ImageView::initPlugin(qt_gui_cpp::PluginContext & context)
{
  widget_ = new QWidget();
  widget_->setObjectName("arc_image_view");
  widget_->setWindowTitle("arc_image_view");
  widget_->setStyleSheet(
    "#toolbar { border-bottom: 1px solid palette(mid); }"
    "#settings_panel { background-color: palette(alternate-base); border-bottom: 1px solid palette(mid); }"
    "#status_bar { background-color: palette(alternate-base); border-top: 1px solid palette(mid); }"
    "#status_bar QPushButton#pause { border: none; padding: 1px; border-radius: 3px; }"
    "#status_bar QPushButton#pause:hover { background-color: palette(midlight); }"
    "#status_bar QPushButton#pause:checked { background-color: palette(mid); }"
    "#toolbar QPushButton { padding: 3px 8px; }"
    "#toolbar QPushButton[iconOnly=\"true\"] { padding: 3px 6px; }"
    "#settings_panel QPushButton { padding: 2px 8px; }");

  auto makeSeparator = [](QWidget * parent) {
    auto * sep = new QFrame(parent);
    sep->setFrameShape(QFrame::VLine);
    sep->setFrameShadow(QFrame::Sunken);
    sep->setFixedHeight(18);
    return sep;
  };

  auto * layout = new QVBoxLayout(widget_);
  layout->setContentsMargins(0, 0, 0, 0);
  layout->setSpacing(0);

  // Primary compact toolbar
  auto * toolbar = new QFrame(widget_);
  toolbar->setObjectName("toolbar");
  auto * controls = new QHBoxLayout(toolbar);
  controls->setContentsMargins(8, 6, 8, 6);
  controls->setSpacing(6);
  topic_ = new QComboBox(toolbar);
  topic_->setObjectName("topic");
  topic_->setEditable(true);
  topic_->setLineEdit(new ElidingLineEdit(topic_));
  topic_->setInsertPolicy(QComboBox::NoInsert);
  topic_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
  topic_->setMinimumContentsLength(10);
  if (topic_->view()) {topic_->view()->setTextElideMode(Qt::ElideMiddle);}
  if (topic_->lineEdit()) {topic_->lineEdit()->setPlaceholderText("Select or enter image topic...");}
  updateTopicTooltip(topic_, {});
  auto * refresh = new QPushButton(toolbar);
  refresh->setObjectName("refresh");
  refresh->setProperty("iconOnly", true);
  refresh->setIcon(widget_->style()->standardIcon(QStyle::SP_BrowserReload));
  refresh->setToolTip("Refresh available image topics");
  auto * fit = new QPushButton(toolbar);
  fit->setObjectName("fit");
  fit->setProperty("iconOnly", true);
  auto updateFitButton = [this, fit](bool fitted) {
    if (fitted) {
      const QIcon icon = QIcon::fromTheme("zoom-original");
      fit->setIcon(icon);
      fit->setText(icon.isNull() ? QStringLiteral("1:1") : QString());
      fit->setToolTip("Actual size (1:1 pixels) — click to toggle Fit / 1:1");
    } else {
      fit->setIcon(QIcon::fromTheme(
        "zoom-fit-best", widget_->style()->standardIcon(QStyle::SP_TitleBarMaxButton)));
      fit->setText(QString());
      fit->setToolTip("Fit full image to view — click to toggle Fit / 1:1 (Middle-button double-click)");
    }
  };
  updateFitButton(true);
  auto * save = new QPushButton(toolbar);
  save->setObjectName("save");
  save->setProperty("iconOnly", true);
  save->setIcon(QIcon::fromTheme("document-save", widget_->style()->standardIcon(QStyle::SP_DialogSaveButton)));
  save->setToolTip("Save full-resolution image");
  settings_toggle_ = new QPushButton(toolbar);
  settings_toggle_->setObjectName("settings_toggle");
  settings_toggle_->setProperty("iconOnly", true);
  settings_toggle_->setCheckable(true);
  settings_toggle_->setChecked(false);
  settings_toggle_->setIcon(QIcon::fromTheme(
    "preferences-system", widget_->style()->standardIcon(QStyle::SP_FileDialogDetailedView)));
  settings_toggle_->setToolTip("Show settings");
  controls->addWidget(topic_, 1);
  controls->addWidget(refresh);
  controls->addWidget(makeSeparator(toolbar));
  controls->addWidget(fit);
  controls->addWidget(save);
  controls->addWidget(makeSeparator(toolbar));
  controls->addWidget(settings_toggle_);
  layout->addWidget(toolbar);

  // Collapsible settings bar (QoS, Rotation, Interpretation, Depth range)
  settings_panel_ = new QFrame(widget_);
  settings_panel_->setObjectName("settings_panel");
  auto * ranges = new QHBoxLayout(settings_panel_);
  ranges->setContentsMargins(8, 5, 8, 5);
  ranges->setSpacing(8);
  qos_ = new QComboBox(settings_panel_);
  qos_->setObjectName("qos");
  qos_->addItems({"Best Effort", "Reliable"});
  auto * rotate = new QPushButton("0°", settings_panel_);
  rotate->setObjectName("rotate");
  rotate->setIcon(QIcon::fromTheme(
    "object-rotate-right", widget_->style()->standardIcon(QStyle::SP_BrowserReload)));
  rotate->setToolTip("Rotate 90° clockwise (0°)");
  mode_ = new QComboBox(settings_panel_);
  mode_->setObjectName("mode");
  mode_->addItems({"Auto", "Image", "Depth"});
  automatic_ = new QCheckBox("Auto range", settings_panel_);
  automatic_->setObjectName("auto_range");
  automatic_->setChecked(true);
  auto makeSettingLabel = [](const QString & text, QWidget * parent) {
    auto * label = new QLabel(text, parent);
    label->setTextInteractionFlags(Qt::TextSelectableByMouse | Qt::TextSelectableByKeyboard);
    label->setCursor(Qt::IBeamCursor);
    return label;
  };
  ranges->addWidget(makeSettingLabel("QoS", settings_panel_));
  ranges->addWidget(qos_);
  ranges->addWidget(makeSeparator(settings_panel_));
  ranges->addWidget(rotate);
  numeric_controls_ = new QWidget(settings_panel_);
  auto * numeric_layout = new QHBoxLayout(numeric_controls_);
  numeric_layout->setContentsMargins(0, 0, 0, 0);
  numeric_layout->setSpacing(8);
  numeric_layout->addWidget(makeSeparator(numeric_controls_));
  numeric_layout->addWidget(makeSettingLabel("Mode", numeric_controls_));
  numeric_layout->addWidget(mode_);
  numeric_layout->addWidget(automatic_);
  ranges->addWidget(numeric_controls_);
  ranges->addStretch();
  settings_panel_->setVisible(false);
  layout->addWidget(settings_panel_);

  // Main canvas and depth legend
  auto * image_layout = new QHBoxLayout();
  image_layout->setContentsMargins(0, 0, 0, 0);
  image_layout->setSpacing(0);
  canvas_ = new ImageCanvas(widget_);
  canvas_->setObjectName("canvas");
  benchmark_enabled_ = context.argv().contains("--benchmark");
  canvas_->setBenchmarkEnabled(benchmark_enabled_);
  legend_ = new LegendWidget(widget_);
  legend_->setObjectName("legend");
  legend_->hide();
  image_layout->addWidget(canvas_, 1);
  image_layout->addWidget(legend_);
  layout->addLayout(image_layout, 1);

  // Unified bottom status bar (status on left, pixel readout on right)
  auto * status_bar = new QFrame(widget_);
  status_bar->setObjectName("status_bar");
  status_bar->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Fixed);
  auto * status_layout = new QHBoxLayout(status_bar);
  status_layout->setContentsMargins(8, 2, 8, 2);
  status_layout->setSpacing(6);
  pause_ = new QPushButton(status_bar);
  pause_->setObjectName("pause");
  pause_->setCheckable(true);
  pause_->setIconSize(QSize(14, 14));
  updatePauseButton(pause_, false);
  status_ = new QLabel("Select an image topic", status_bar);
  status_->setObjectName("status");
  status_->setTextInteractionFlags(Qt::TextSelectableByMouse | Qt::TextSelectableByKeyboard);
  status_->setCursor(Qt::IBeamCursor);
  status_->setAlignment(Qt::AlignLeft | Qt::AlignVCenter);
  status_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
  pixel_ = new QLabel(status_bar);
  pixel_->setObjectName("pixel");
  pixel_->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
  pixel_->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Fixed);
  const int row_height = std::max({
    status_->sizeHint().height(),
    status_->fontMetrics().height() + 6,
    pixel_->fontMetrics().height() + 6});
  pause_->setFixedSize(row_height, row_height);
  status_->setFixedHeight(row_height);
  pixel_->setFixedHeight(row_height);
  status_layout->addWidget(pause_);
  status_layout->addWidget(status_, 1);
  status_layout->addSpacing(6);
  status_layout->addWidget(pixel_);
  layout->addWidget(status_bar);
  context.addWidget(widget_);
  reception_ = std::make_shared<Reception>();
  pipeline_ = std::make_shared<Pipeline>();
  canvas_->workerCpuSeconds = [pipeline = pipeline_]() {
    return pipeline->worker_cpu_s.load(std::memory_order_relaxed);
  };
  worker_ = std::thread([this, pipeline = pipeline_]() {workerLoop(pipeline);});

  connect(settings_toggle_, &QPushButton::toggled, this, [this](bool checked) {
    settings_panel_->setVisible(checked);
    settings_toggle_->setToolTip(checked ? "Hide settings" : "Show settings");
  });

  connect(refresh, &QPushButton::clicked, this, [this]() {refreshTopics();});
  connect(topic_->lineEdit(), &QLineEdit::editingFinished, this, [this]() {changeTopic();});
  connect(topic_, QOverload<int>::of(&QComboBox::activated), this, [this](int) {
    changeTopic();
    topic_->clearFocus();
  });
  connect(qos_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) {subscribe();});
  connect(pause_, &QPushButton::toggled, this, [this](bool checked) {setPaused(checked);});
  connect(fit, &QPushButton::clicked, this, [this]() {
    if (canvas_->isFitted()) {
      canvas_->actualSize(true);
    } else {
      canvas_->fitImage(true);
    }
  });
  canvas_->fitStateChanged = updateFitButton;
  connect(rotate, &QPushButton::clicked, this, [this, rotate]() {
    rotation_ = (rotation_ + 90) % 360;
    rotate->setText(QString("%1°").arg(rotation_));
    rotate->setToolTip(QString("Rotate 90° clockwise (%1°)").arg(rotation_));
    syncPipelineSettings();
    render();
    updateStatus();
  });
  connect(save, &QPushButton::clicked, this, [this]() {saveImage();});
  connect(mode_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int index) {
    const Mode previous = settings_.mode;
    settings_.mode = static_cast<Mode>(index);
    if (settings_.mode != previous) {
      legend_->resetTrack();
      if (!settings_.automatic && displayed_) {
        Settings probe = settings_;
        probe.automatic = true;
        const auto auto_result = std::visit(
          [&probe](const auto & message) {return process(*message, probe);}, *displayed_);
        if (auto_result.valid) {
          settings_.minimum = auto_result.minimum;
          settings_.maximum = auto_result.maximum;
          if (settings_.minimum == settings_.maximum) {
            settings_.minimum = auto_result.depth ? std::max(0.0, settings_.minimum - 0.5) : settings_.minimum - 0.5;
            settings_.maximum = std::max(settings_.minimum + 1.0, settings_.maximum + 0.5);
          }
        }
      }
    }
    syncPipelineSettings();
    render();
  });
  connect(automatic_, &QCheckBox::toggled, this, [this](bool checked) {
    if (!checked && !manual_initialized_) {
      double low = 0, high = 10;
      if (result_.valid && (result_.depth || result_.values.type() == CV_64F)) {
        low = result_.minimum; high = result_.maximum;
        if (low == high) {low = std::max(0.0, low - 0.5); high = std::max(low + 1.0, high + 0.5);}
      }
      settings_.minimum = low;
      settings_.maximum = high;
      manual_initialized_ = true;
    }
    settings_.automatic = checked;
    if (checked) {legend_->resetTrack();}
    syncPipelineSettings();
    render();
  });
  legend_->rangeChanged = [this](double low, double high) {
    settings_.automatic = false;
    settings_.minimum = low;
    settings_.maximum = high;
    manual_initialized_ = true;
    {
      const QSignalBlocker blocker(automatic_);
      automatic_->setChecked(false);
    }
    syncPipelineSettings();
    render();
  };
  legend_->resetRange = [this]() {
    if (!result_.valid) {return;}
    double low = result_.data_minimum;
    double high = result_.data_maximum;
    if (low == high) {
      low = result_.depth ? std::max(0.0, low - 0.5) : low - 0.5;
      high = std::max(low + 1.0, high + 0.5);
    }
    settings_.minimum = low;
    settings_.maximum = high;
    manual_initialized_ = true;
    syncPipelineSettings();
    render();
  };
  canvas_->pixelChanged = [this](int x, int y) {showPixel(x, y);};
  timer_ = new QTimer(widget_);
  connect(timer_, &QTimer::timeout, this, [this]() {tick();});
  timer_->start(200);
  refreshTopics();
}

void ImageView::refreshTopics()
{
  const QString current = topic_->currentText();
  const QSignalBlocker blocker(topic_);
  topic_->clear();
  topic_->addItem("");
  for (const auto & entry : node_->get_topic_names_and_types()) {
    if (std::find(entry.second.begin(), entry.second.end(), "sensor_msgs/msg/Image") != entry.second.end() ||
      std::find(entry.second.begin(), entry.second.end(), "sensor_msgs/msg/CompressedImage") != entry.second.end())
    {topic_->addItem(QString::fromStdString(entry.first));}
  }
  topic_->setEditText(current);
}

void ImageView::changeTopic()
{
  const QString selected = topic_->currentText().trimmed();
  if (selected == topic_name_) {return;}
  topic_name_ = selected;
  updateTopicTooltip(topic_, topic_name_);
  displayed_.reset(); result_ = ImageResult{};
  canvas_->resetBenchmark();
  canvas_->setImage(QImage()); legend_->resetTrack(); legend_->hide(); pixel_->clear();
  numeric_controls_->setVisible(true);
  {
    const QSignalBlocker blocker(pause_);
    pause_->setChecked(false);
  }
  paused_ = false;
  has_displayed_status_ = false;
  updatePauseButton(pause_, false);
  mode_->setCurrentIndex(0);
  settings_.mode = Mode::Auto;
  syncPipelineSettings();
  subscribe();
}

void ImageView::subscribe()
{
  raw_sub_.reset(); compressed_sub_.reset();
  reception_ = std::make_shared<Reception>();
  subscription_error_.clear();
  has_displayed_status_ = false;
  uint64_t sub_generation = 0;
  if (pipeline_) {
    std::lock_guard<std::mutex> lock(pipeline_->mutex);
    sub_generation = ++pipeline_->generation;
    pipeline_->paused = paused_;
    pipeline_->settings = settings_;
    pipeline_->rotation = rotation_;
    pipeline_->job.reset();
    pipeline_->ready.reset();
  }
  if (topic_name_.isEmpty()) {status_->setText("Select an image topic"); return;}
  try {
    resolved_topic_ = node_->get_node_topics_interface()->resolve_topic_name(topic_name_.toStdString());
  } catch (const std::exception & e) {
    subscription_error_ = QString("Subscription failed: ") + e.what();
    status_->setText(subscription_error_);
    return;
  }
  const bool name_suggests_compressed = topic_name_.endsWith("/compressed") || topic_name_.endsWith("/compressedDepth");
  const auto publisher_type = publisherIsCompressed(node_, resolved_topic_, name_suggests_compressed);
  if (!publisher_type) {
    status_->setText("Waiting for image publisher");
    return;
  }
  subscribed_compressed_ = *publisher_type;
  auto state = reception_;
  auto pipeline = pipeline_;
  rclcpp::SubscriptionOptions options;
  options.event_callbacks.incompatible_qos_callback = [state](rclcpp::QOSRequestedIncompatibleQoSInfo &) {
    std::lock_guard<std::mutex> lock(state->mutex); state->qos_error = true;
  };
  auto receive = [state, pipeline, sub_generation](auto message) {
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
      state->pending = Message(message);
      state->qos_error = false;
    }
    if (!pipeline) {return;}
    bool notify = false;
    {
      std::lock_guard<std::mutex> lock(pipeline->mutex);
      if (!pipeline->stop && !pipeline->paused && pipeline->generation == sub_generation) {
        pipeline->job = Message(message);
        pipeline->job_generation = sub_generation;
        notify = true;
      }
    }
    if (notify) {pipeline->cv.notify_one();}
  };
  auto qos = rclcpp::QoS(rclcpp::KeepLast(1));
  if (qos_->currentIndex() == 0) {qos.best_effort();} else {qos.reliable();}
  try {
    if (subscribed_compressed_) {
      compressed_sub_ = node_->create_subscription<sensor_msgs::msg::CompressedImage>(
        topic_name_.toStdString(), qos,
        [receive](sensor_msgs::msg::CompressedImage::ConstSharedPtr message) {receive(message);}, options);
    } else {
      raw_sub_ = node_->create_subscription<sensor_msgs::msg::Image>(
        topic_name_.toStdString(), qos,
        [receive](sensor_msgs::msg::Image::ConstSharedPtr message) {receive(message);}, options);
    }
    status_->setText("Waiting for image");
  } catch (const std::exception & e) {
    subscription_error_ = QString("Subscription failed: ") + e.what();
    status_->setText(subscription_error_);
  }
}

void ImageView::workerLoop(const std::shared_ptr<Pipeline> & pipeline)
{
  while (true) {
    Message message;
    Settings settings;
    int rotation = 0;
    uint64_t generation = 0;
    {
      std::unique_lock<std::mutex> lock(pipeline->mutex);
      pipeline->cv.wait(lock, [&pipeline]() {return pipeline->stop || pipeline->job.has_value();});
      if (pipeline->stop) {return;}
      message = std::move(*pipeline->job);
      pipeline->job.reset();
      generation = pipeline->job_generation;
      settings = pipeline->settings;
      rotation = pipeline->rotation;
    }
    const auto t0 = std::chrono::steady_clock::now();
    ImageResult result = processFrame(message, settings, rotation);
    const double process_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
#ifdef RUSAGE_THREAD
    pipeline->worker_cpu_s.store(cpuSeconds(RUSAGE_THREAD), std::memory_order_relaxed);
#endif

    bool notify_ui = false;
    {
      std::lock_guard<std::mutex> lock(pipeline->mutex);
      if (pipeline->stop || pipeline->paused || generation != pipeline->generation) {
        continue;
      }
      pipeline->ready = ReadyFrame{std::move(message), std::move(result), generation, process_ms};
      if (!pipeline->present_scheduled.exchange(true, std::memory_order_acq_rel)) {
        notify_ui = true;
      }
    }
    if (notify_ui && widget_) {
      QMetaObject::invokeMethod(widget_, [this]() {presentReady();}, Qt::QueuedConnection);
    }
  }
}

void ImageView::presentReady()
{
  if (!pipeline_) {return;}
  pipeline_->present_scheduled.store(false, std::memory_order_release);
  std::optional<ReadyFrame> frame;
  {
    std::lock_guard<std::mutex> lock(pipeline_->mutex);
    if (!paused_ && pipeline_->ready && pipeline_->ready->generation == pipeline_->generation) {
      frame = std::move(pipeline_->ready);
    }
    pipeline_->ready.reset();
  }
  if (!frame) {return;}
  displayed_ = std::move(frame->message);
  result_ = std::move(frame->result);
  const bool measure = canvas_->needsBenchmarkSample();
  const auto t0 = measure ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
  applyResult();
  if (measure) {
    const double ui_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    canvas_->armBenchmark(frame->process_ms + ui_ms);
  }
  if (!has_displayed_status_ || !result_.error.empty()) {
    has_displayed_status_ = true;
    updateStatus();
  }
}

void ImageView::syncPipelineSettings(bool drop_ready)
{
  if (!pipeline_) {return;}
  std::lock_guard<std::mutex> lock(pipeline_->mutex);
  pipeline_->paused = paused_;
  pipeline_->settings = settings_;
  pipeline_->rotation = rotation_;
  if (drop_ready) {pipeline_->ready.reset();}
}

void ImageView::tick()
{
  updateStatus();
}

void ImageView::updateStatus()
{
  if (topic_name_.isEmpty()) {return;}
  if (!subscription_error_.isEmpty()) {setStatusText(status_, subscription_error_); return;}
  auto state = reception_;
  std::chrono::steady_clock::time_point last;
  double hz;
  double bytes_per_sec;
  bool incompatible;
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    last = state->last_received; hz = state->hz; bytes_per_sec = state->bytes_per_sec; incompatible = state->qos_error;
  }
  if (last.time_since_epoch().count() == 0) {
    setStatusText(status_, incompatible ? "QoS incompatible; change reliability" : "Waiting for image");
    // A manually entered topic may appear later with a different message type.
    const auto now = std::chrono::steady_clock::now();
    if (now - last_graph_check_ >= std::chrono::seconds(1)) {
      last_graph_check_ = now;
      const auto actual = publisherIsCompressed(node_, resolved_topic_, subscribed_compressed_);
      if (actual && ((!raw_sub_ && !compressed_sub_) || *actual != subscribed_compressed_)) {subscribe();}
    }
    return;
  }
  const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - last).count();
  QStringList states;
  if (incompatible) {states << "QoS incompatible; change reliability";}
  if (!result_.error.empty()) {states << "Decode failed: " + QString::fromStdString(result_.error);}
  if (elapsed > 2) {states << QString("Interrupted (%1 s since last image)").arg(elapsed, 0, 'f', 1);}
  if (result_.depth && !result_.valid && !result_.image.isNull()) {states << "No valid depth values";}
  if (!result_.image.isNull()) {
    states << QString("%1 x %2 | %3 | %4 Hz | %5").arg(result_.image.width()).arg(result_.image.height())
      .arg(QString::fromStdString(result_.encoding)).arg(hz, 0, 'f', 1).arg(formatBandwidth(bytes_per_sec));
  }
  setStatusText(status_, states.join(" | "));
}

void ImageView::render()
{
  if (!displayed_) {return;}
  result_ = processFrame(*displayed_, settings_, rotation_);
  applyResult();
}

void ImageView::applyResult()
{
  canvas_->setImage(result_.image, result_.values, result_.depth);
  const bool show_legend = hasLegend(result_);
  legend_->setVisible(show_legend);
  if (show_legend) {legend_->setState(result_, settings_);}
  numeric_controls_->setVisible(result_.image.isNull() || show_legend);
}

void ImageView::setPaused(bool paused)
{
  paused_ = paused;
  updatePauseButton(pause_, paused);
  syncPipelineSettings(paused);
  if (!paused && reception_ && pipeline_) {
    std::optional<Message> latest;
    {
      std::lock_guard<std::mutex> lock(reception_->mutex);
      if (reception_->pending) {
        latest = std::move(reception_->pending);
        reception_->pending.reset();
      }
    }
    if (latest) {
      {
        std::lock_guard<std::mutex> lock(pipeline_->mutex);
        pipeline_->job = std::move(*latest);
        pipeline_->job_generation = pipeline_->generation;
      }
      pipeline_->cv.notify_one();
    }
  }
}

void ImageView::showPixel(int x, int y)
{
  if (x < 0 || y < 0 || x >= result_.image.width() || y >= result_.image.height() || result_.values.empty()) {
    pixel_->clear(); return;
  }
  QString value;
  if (result_.values.type() == CV_64F) {
    const double v = result_.values.at<double>(y, x);
    value = QString::number(v, 'g', 7) + (result_.depth ? " m" : "");
    if (result_.depth && (!std::isfinite(v) || v <= 0)) {value = "invalid";}
  } else if (result_.values.depth() == CV_8U || result_.values.depth() == CV_16U) {
    QStringList channels;
    const int count = result_.values.channels();
    for (int i = 0; i < count; ++i) {
      const int offset = x * count + i;
      const unsigned int v = result_.values.depth() == CV_8U ?
        result_.values.ptr<uint8_t>(y)[offset] : result_.values.ptr<uint16_t>(y)[offset];
      channels << QString::number(v);
    }
    value = QString::fromStdString(result_.encoding) + " (" + channels.join(", ") + ")";
  } else {
    value = "unsupported pixel value";
  }
  pixel_->setText(QString("(%1, %2): %3").arg(x).arg(y).arg(value));
}

QImage ImageView::snapshot() const
{
  if (!hasLegend(result_)) {return result_.image.copy();}
  const int h = std::max(result_.image.height(), 80);
  QImage output(result_.image.width() + 125, h, QImage::Format_RGB888);
  output.fill(Qt::white);
  QPainter painter(&output);
  painter.drawImage(0, 0, result_.image);
  painter.drawImage(result_.image.width(), 0, legendImage(result_, h));
  return output;
}

void ImageView::saveImage()
{
  const QImage image = snapshot();
  if (image.isNull()) {status_->setText("No image to save"); return;}
  QString name = topic_name_;
  name.replace(QRegularExpression("[^A-Za-z0-9_-]+"), "_");
  if (name.isEmpty()) {name = "image";}
  name += "_" + QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss");
  QFileDialog dialog(widget_, "Save image", name);
  dialog.setAcceptMode(QFileDialog::AcceptSave);
  dialog.setNameFilters({"PNG image (*.png)", "JPEG image (*.jpg *.jpeg)", "BMP image (*.bmp)"});
  dialog.setDefaultSuffix("png");
  connect(&dialog, &QFileDialog::filterSelected, &dialog, [&dialog](const QString & filter) {
    dialog.setDefaultSuffix(filter.startsWith("JPEG") ? "jpg" : filter.startsWith("BMP") ? "bmp" : "png");
  });
  if (dialog.exec() != QDialog::Accepted || dialog.selectedFiles().isEmpty()) {return;}
  const QString file = dialog.selectedFiles().first();
  if (!file.isEmpty() && !image.save(file)) {status_->setText("Failed to save image: " + file);}
}

void ImageView::shutdownPlugin()
{
  if (timer_) {timer_->stop();}
  raw_sub_.reset();
  compressed_sub_.reset();
  if (pipeline_) {
    {
      std::lock_guard<std::mutex> lock(pipeline_->mutex);
      pipeline_->stop = true;
      pipeline_->job.reset();
      pipeline_->ready.reset();
    }
    pipeline_->cv.notify_all();
  }
  if (worker_.joinable()) {worker_.join();}
  reception_.reset();
  pipeline_.reset();
}

void ImageView::saveSettings(qt_gui_cpp::Settings &, qt_gui_cpp::Settings & instance) const
{
  instance.setValue("topic", topic_name_);
  instance.setValue("mode", static_cast<int>(settings_.mode));
  instance.setValue("automatic", settings_.automatic);
  instance.setValue("minimum", settings_.minimum);
  instance.setValue("maximum", settings_.maximum);
  instance.setValue("manual_initialized", manual_initialized_);
  instance.setValue("rotation", rotation_);
}

void ImageView::restoreSettings(const qt_gui_cpp::Settings &, const qt_gui_cpp::Settings & instance)
{
  const int saved_rotation = instance.value("rotation", 0).toInt();
  rotation_ = (saved_rotation == 90 || saved_rotation == 180 || saved_rotation == 270) ? saved_rotation : 0;
  if (auto * rotate = widget_->findChild<QPushButton *>("rotate")) {
    rotate->setText(QString("%1°").arg(rotation_));
    rotate->setToolTip(QString("Rotate 90° clockwise (%1°)").arg(rotation_));
  }
  settings_.minimum = instance.value("minimum", 0.0).toDouble();
  settings_.maximum = instance.value("maximum", 10.0).toDouble();
  manual_initialized_ = instance.value("manual_initialized", false).toBool();
  automatic_->setChecked(instance.value("automatic", true).toBool());
  topic_->setEditText(instance.value("topic", "").toString());
  changeTopic();
  const int saved_mode = std::clamp(instance.value("mode", 0).toInt(), 0, 2);
  {
    const QSignalBlocker block_mode(mode_);
    mode_->setCurrentIndex(saved_mode);
  }
  settings_.mode = static_cast<Mode>(saved_mode);
  syncPipelineSettings(false);
  legend_->setState(result_, settings_);
}
}

PLUGINLIB_EXPORT_CLASS(arc_rqt_plugins::ImageView, rqt_gui_cpp::Plugin)
