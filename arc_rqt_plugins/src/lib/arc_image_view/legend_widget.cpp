#include "legend_widget.h"

#include <algorithm>
#include <cmath>
#include <QMouseEvent>
#include <QPainter>
#include <QPalette>
#include <QPolygon>

namespace arc_rqt_plugins
{
bool hasLegend(const ImageResult & result)
{
  return !result.image.isNull() && (result.depth || result.values.type() == CV_64F);
}

QColor legendColor(bool depth, int level)
{
  return depth ? depthColor(level) : QColor(level, level, level);
}

QString legendValueText(const ImageResult & result, double value)
{
  if (result.depth) {
    return QString::number(value, 'f', 2) + " m";
  }
  return QString::number(std::lround(value));
}

// Depth uses red (near) to blue (far); numeric grayscale uses black (min) to white (max).
QImage legendImage(const ImageResult & result, int height, int width)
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

LegendWidget::LegendWidget(QWidget * parent)
: QWidget(parent)
{
  setFixedWidth(76);
  setMouseTracking(true);
  setToolTip("Drag handles to adjust range; middle-button double-click to reset range");
}

void LegendWidget::resetTrack()
{
  track_initialized_ = false;
  active_ = Handle::None;
  hover_ = Handle::None;
}

void LegendWidget::setState(const ImageResult & result, const Settings & settings)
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

void LegendWidget::paintEvent(QPaintEvent *)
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

void LegendWidget::mousePressEvent(QMouseEvent * event)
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

void LegendWidget::mouseMoveEvent(QMouseEvent * event)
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

void LegendWidget::mouseReleaseEvent(QMouseEvent * event)
{
  if (event->button() == Qt::LeftButton && active_ != Handle::None) {
    active_ = Handle::None;
    update();
    event->accept();
  }
}

void LegendWidget::mouseDoubleClickEvent(QMouseEvent * event)
{
  if (event->button() == Qt::MiddleButton && resetRange) {
    active_ = Handle::None;
    resetTrack();
    resetRange();
    event->accept();
  }
}

void LegendWidget::leaveEvent(QEvent * event)
{
  if (hover_ != Handle::None) {
    hover_ = Handle::None;
    setCursor(Qt::ArrowCursor);
    update();
  }
  QWidget::leaveEvent(event);
}

void LegendWidget::updateTrack(const ImageResult & result)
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

int LegendWidget::valueToY(double value) const
{
  const int top = barTop();
  const int bottom = barBottom();
  if (track_max_ <= track_min_) {return (top + bottom) / 2;}
  const double t = std::clamp((value - track_min_) / (track_max_ - track_min_), 0.0, 1.0);
  return bottom - static_cast<int>(std::lround(t * static_cast<double>(bottom - top)));
}

double LegendWidget::yToValue(int y) const
{
  const int top = barTop();
  const int bottom = barBottom();
  const double t = std::clamp(
    static_cast<double>(bottom - y) / static_cast<double>(bottom - top), 0.0, 1.0);
  return track_min_ + t * (track_max_ - track_min_);
}

LegendWidget::Handle LegendWidget::hitTest(int y) const
{
  const int d_min = std::abs(y - valueToY(range_min_));
  const int d_max = std::abs(y - valueToY(range_max_));
  if (std::min(d_min, d_max) > 10) {return Handle::None;}
  return d_min <= d_max ? Handle::Min : Handle::Max;
}

void LegendWidget::dragTo(int y)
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
}
