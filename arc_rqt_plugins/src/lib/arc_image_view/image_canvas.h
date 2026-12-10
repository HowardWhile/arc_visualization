#pragma once

#include "benchmark_overlay.h"
#include <functional>
#include <opencv2/core.hpp>
#include <QGraphicsScene>
#include <QGraphicsView>
#include <QImage>
#include <QPoint>
#include <QPointF>
#include <QTimer>

class QGraphicsPixmapItem;

namespace arc_rqt_plugins
{
class ImageCanvas : public QGraphicsView
{
public:
  explicit ImageCanvas(QWidget * parent = nullptr);

  void setImage(const QImage & image, const cv::Mat & values = cv::Mat(), bool depth = false);
  bool isFitted() const {return fit_;}
  void fitImage(bool animate = false);
  void actualSize(bool animate = false);

  void setBenchmarkEnabled(bool enabled) {benchmark_.setEnabled(enabled);}
  void resetBenchmark() {benchmark_.reset();}
  bool needsBenchmarkSample() const {return benchmark_.isEnabled();}
  void armBenchmark(double render_ms) {benchmark_.arm(render_ms);}
  void setWorkerCpuProvider(std::function<double()> provider)
  {
    benchmark_.workerCpuSeconds = std::move(provider);
  }

  std::function<void(int, int)> pixelChanged;
  std::function<void(bool)> fitStateChanged;

protected:
  void paintEvent(QPaintEvent * event) override;
  void resizeEvent(QResizeEvent * event) override;
  void wheelEvent(QWheelEvent * event) override;
  void drawForeground(QPainter * painter, const QRectF & rect) override;
  void mousePressEvent(QMouseEvent * event) override;
  void mouseDoubleClickEvent(QMouseEvent * event) override;
  void mouseMoveEvent(QMouseEvent * event) override;
  void leaveEvent(QEvent * event) override;

private:
  enum class ZoomMode { Wheel, Fit };
  void stepZoom();
  double fitScale() const;
  QString formatCellValue(int x, int y, double cell) const;
  void setFitState(bool fitted);
  void updatePixel();

  QGraphicsScene scene_;
  QGraphicsPixmapItem * item_ = nullptr;
  QTimer zoom_timer_;
  BenchmarkOverlay benchmark_;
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
  QPoint mouse_position_;
};
}
