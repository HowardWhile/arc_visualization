#include "image_canvas.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <QGraphicsPixmapItem>
#include <QMouseEvent>
#include <QPainter>
#include <QStringList>
#include <QTransform>
#include <QWheelEvent>

namespace arc_rqt_plugins
{
ImageCanvas::ImageCanvas(QWidget * parent)
: QGraphicsView(parent),
  scene_(this),
  benchmark_(this, [this]() {viewport()->update();})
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
}

void ImageCanvas::setImage(const QImage & image, const cv::Mat & values, bool depth)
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

void ImageCanvas::fitImage(bool animate)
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

void ImageCanvas::actualSize(bool animate)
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

void ImageCanvas::paintEvent(QPaintEvent * event)
{
  if (!benchmark_.isEnabled()) {
    QGraphicsView::paintEvent(event);
    return;
  }
  const auto t0 = std::chrono::steady_clock::now();
  QGraphicsView::paintEvent(event);
  const double paint_ms =
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  benchmark_.onPainted(paint_ms);
  benchmark_.draw(viewport());
}

void ImageCanvas::resizeEvent(QResizeEvent * event)
{
  QGraphicsView::resizeEvent(event);
  if (fit_) {fitImage();}
}

void ImageCanvas::wheelEvent(QWheelEvent * event)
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

void ImageCanvas::drawForeground(QPainter * painter, const QRectF & rect)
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

void ImageCanvas::mousePressEvent(QMouseEvent * event)
{
  if (event->button() == Qt::LeftButton && zoom_timer_.isActive() && zoom_mode_ == ZoomMode::Fit) {
    zoom_timer_.stop();
    setFitState(false);
  }
  QGraphicsView::mousePressEvent(event);
}

void ImageCanvas::mouseDoubleClickEvent(QMouseEvent * event)
{
  if (event->button() == Qt::MiddleButton) {
    fitImage(true);
    event->accept();
    return;
  }
  QGraphicsView::mouseDoubleClickEvent(event);
}

void ImageCanvas::mouseMoveEvent(QMouseEvent * event)
{
  mouse_position_ = event->pos();
  hovering_ = true;
  QGraphicsView::mouseMoveEvent(event);
  updatePixel();
}

void ImageCanvas::leaveEvent(QEvent * event)
{
  hovering_ = false;
  if (pixelChanged) {pixelChanged(-1, -1);}
  QGraphicsView::leaveEvent(event);
}

void ImageCanvas::stepZoom()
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

double ImageCanvas::fitScale() const
{
  const QSizeF pix = item_->boundingRect().size();
  const QSizeF vp = viewport()->size();
  if (pix.width() <= 0 || pix.height() <= 0 || vp.width() <= 0 || vp.height() <= 0) {
    return 1.0;
  }
  return std::min(vp.width() / pix.width(), vp.height() / pix.height());
}

QString ImageCanvas::formatCellValue(int x, int y, double cell) const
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

void ImageCanvas::setFitState(bool fitted)
{
  if (fit_ == fitted) {return;}
  fit_ = fitted;
  if (fitStateChanged) {fitStateChanged(fit_);}
}

void ImageCanvas::updatePixel()
{
  if (!hovering_ || !pixelChanged) {return;}
  const QPointF p = item_->mapFromScene(mapToScene(mouse_position_));
  pixelChanged(static_cast<int>(std::floor(p.x())), static_cast<int>(std::floor(p.y())));
}
}
