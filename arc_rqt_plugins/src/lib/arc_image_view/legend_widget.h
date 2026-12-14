#pragma once

#include "image_processor.h"
#include <functional>
#include <QColor>
#include <QImage>
#include <QString>
#include <QWidget>

namespace arc_rqt_plugins
{
bool hasLegend(const ImageResult & result);
QColor legendColor(bool depth, int level);
QString legendValueText(const ImageResult & result, double value);
QImage legendImage(const ImageResult & result, int height, int width = 125);

class LegendWidget : public QWidget
{
public:
  explicit LegendWidget(QWidget * parent = nullptr);

  void resetTrack();
  void setState(const ImageResult & result, const Settings & settings);

  std::function<void(double, double)> rangeChanged;
  std::function<void()> resetRange;

protected:
  void paintEvent(QPaintEvent * event) override;
  void mousePressEvent(QMouseEvent * event) override;
  void mouseMoveEvent(QMouseEvent * event) override;
  void mouseReleaseEvent(QMouseEvent * event) override;
  void mouseDoubleClickEvent(QMouseEvent * event) override;
  void leaveEvent(QEvent * event) override;

private:
  enum class Handle { None, Min, Max };
  int barTop() const {return 34;}
  int barBottom() const {return std::max(height() - 20, barTop() + 40);}
  void updateTrack(const ImageResult & result);
  int valueToY(double value) const;
  double yToValue(int y) const;
  Handle hitTest(int y) const;
  void dragTo(int y);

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
}
