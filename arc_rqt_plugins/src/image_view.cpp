#include "image_view.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDateTime>
#include <QDoubleSpinBox>
#include <QFileDialog>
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
#include <QTimer>
#include <QVBoxLayout>
#include <QWheelEvent>
#include <pluginlib/class_list_macros.hpp>

namespace arc_rqt_plugins
{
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
  void fitImage()
  {
    zoom_timer_.stop();
    fit_ = true;
    if (!item_->pixmap().isNull()) {fitInView(item_, Qt::KeepAspectRatio);}
    updatePixel();
  }
  std::function<void(int, int)> pixelChanged;
protected:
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
    const double base = zoom_timer_.isActive() ? target_scale_ : current;
    const double steps = static_cast<double>(event->angleDelta().y()) / 120.0;
    target_scale_ = std::clamp(base * std::pow(1.25, steps), min_scale, max_scale);
    zoom_viewport_pos_ = event->position();
    zoom_scene_pos_ = mapToScene(zoom_viewport_pos_.toPoint());
    if (std::abs(target_scale_ - current) / current < 1e-4) {
      zoom_timer_.stop();
      event->accept();
      return;
    }
    fit_ = false;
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
  void stepZoom()
  {
    const double current = transform().m11();
    if (item_->pixmap().isNull() || current <= 0) {zoom_timer_.stop(); return;}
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
  void updatePixel()
  {
    if (!hovering_ || !pixelChanged) {return;}
    const QPointF p = item_->mapFromScene(mapToScene(mouse_position_));
    pixelChanged(static_cast<int>(std::floor(p.x())), static_cast<int>(std::floor(p.y())));
  }
  QGraphicsScene scene_;
  QGraphicsPixmapItem * item_;
  QTimer zoom_timer_;
  double target_scale_ = 1.0;
  QPointF zoom_viewport_pos_;
  QPointF zoom_scene_pos_;
  QImage image_;
  cv::Mat values_;
  bool depth_ = false;
  bool fit_ = true;
  bool hovering_ = false;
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
  return QString::number(value, 'g', 5) + (result.depth ? " m" : "");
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
    const double t = static_cast<double>(y - top) / static_cast<double>(bottom - top);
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
      legendValueText(result, result.minimum));
    painter.drawText(QRect(30, height - 35, width - 30, 35), Qt::AlignVCenter,
      legendValueText(result, result.maximum));
  }
  return image;
}

class LegendWidget : public QWidget
{
public:
  explicit LegendWidget(QWidget * parent = nullptr) : QWidget(parent) {setFixedWidth(116);}
  void setResult(const ImageResult & result) {result_ = result; update();}
protected:
  void paintEvent(QPaintEvent *) override
  {
    QPainter painter(this);
    const QColor bg = palette().color(QPalette::Window);
    const QColor fg = palette().color(QPalette::WindowText);
    const QColor border = palette().color(QPalette::Mid);
    painter.fillRect(rect(), bg);
    painter.setPen(border);
    painter.drawLine(0, 0, 0, height());
    painter.setPen(fg);
    if (!result_.valid) {
      painter.drawText(rect().adjusted(6, 6, -6, -6), Qt::AlignCenter | Qt::TextWordWrap,
        result_.depth ? QStringLiteral("No valid\ndepth values") : QStringLiteral("No valid\nvalues"));
      return;
    }
    const int pad = 16;
    const int top = pad;
    const int bottom = std::max(height() - pad, top + 20);
    const int bar_left = 12;
    const int bar_width = 16;
    const int bar_right = bar_left + bar_width;
    for (int y = top; y <= bottom; ++y) {
      const double t = static_cast<double>(y - top) / static_cast<double>(bottom - top);
      const int level = result_.minimum == result_.maximum ? 128 : static_cast<int>(std::lround(t * 255));
      painter.setPen(legendColor(result_.depth, level));
      painter.drawLine(bar_left, y, bar_right, y);
    }
    painter.setPen(border);
    painter.drawRect(bar_left, top, bar_width, bottom - top);
    painter.setPen(fg);
    const int text_left = bar_right + 8;
    const int text_width = width() - text_left - 4;
    if (result_.minimum == result_.maximum) {
      painter.drawLine(bar_right + 1, (top + bottom) / 2, bar_right + 5, (top + bottom) / 2);
      painter.drawText(QRect(text_left, (top + bottom) / 2 - 12, text_width, 24),
        Qt::AlignVCenter | Qt::AlignLeft, legendValueText(result_, result_.minimum));
    } else {
      painter.drawLine(bar_right + 1, top, bar_right + 5, top);
      painter.drawText(QRect(text_left, top - 10, text_width, 20),
        Qt::AlignVCenter | Qt::AlignLeft, legendValueText(result_, result_.minimum));
      painter.drawLine(bar_right + 1, bottom, bar_right + 5, bottom);
      painter.drawText(QRect(text_left, bottom - 10, text_width, 20),
        Qt::AlignVCenter | Qt::AlignLeft, legendValueText(result_, result_.maximum));
    }
  }
private:
  ImageResult result_;
};

static void updatePauseButton(QPushButton * button, bool paused)
{
  button->setIcon(paused ?
    QIcon::fromTheme("media-playback-start", button->style()->standardIcon(QStyle::SP_MediaPlay)) :
    QIcon::fromTheme("media-playback-pause", button->style()->standardIcon(QStyle::SP_MediaPause)));
  button->setToolTip(paused ? "Resume frame updates" : "Pause frame updates");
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

ImageView::ImageView() {setObjectName("arc_image_view");}

void ImageView::initPlugin(qt_gui_cpp::PluginContext & context)
{
  widget_ = new QWidget();
  widget_->setObjectName("arc_image_view");
  widget_->setWindowTitle("arc_image_view");
  widget_->setStyleSheet(
    "#toolbar { border-bottom: 1px solid palette(mid); }"
    "#settings_panel { background-color: palette(alternate-base); border-bottom: 1px solid palette(mid); }"
    "#settings_panel QDoubleSpinBox[readOnly=\"true\"] { color: palette(disabled, text); }"
    "#status_bar { background-color: palette(alternate-base); border-top: 1px solid palette(mid); }"
    "#toolbar QPushButton { padding: 3px 8px; }"
    "#toolbar QPushButton[iconOnly=\"true\"] { padding: 3px 6px; }");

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
  topic_->setInsertPolicy(QComboBox::NoInsert);
  topic_->setMinimumContentsLength(20);
  if (topic_->lineEdit()) {topic_->lineEdit()->setPlaceholderText("Select or enter image topic...");}
  auto * refresh = new QPushButton(toolbar);
  refresh->setObjectName("refresh");
  refresh->setProperty("iconOnly", true);
  refresh->setIcon(widget_->style()->standardIcon(QStyle::SP_BrowserReload));
  refresh->setToolTip("Refresh available image topics");
  pause_ = new QPushButton(toolbar);
  pause_->setObjectName("pause");
  pause_->setProperty("iconOnly", true);
  pause_->setCheckable(true);
  updatePauseButton(pause_, false);
  auto * fit = new QPushButton(toolbar);
  fit->setObjectName("fit");
  fit->setProperty("iconOnly", true);
  fit->setIcon(QIcon::fromTheme("zoom-fit-best", widget_->style()->standardIcon(QStyle::SP_TitleBarMaxButton)));
  fit->setToolTip("Fit full image to view");
  auto * save = new QPushButton(toolbar);
  save->setObjectName("save");
  save->setProperty("iconOnly", true);
  save->setIcon(QIcon::fromTheme("document-save", widget_->style()->standardIcon(QStyle::SP_DialogSaveButton)));
  save->setToolTip("Save full-resolution image");
  settings_toggle_ = new QPushButton("Settings ▾", toolbar);
  settings_toggle_->setObjectName("settings_toggle");
  settings_toggle_->setCheckable(true);
  settings_toggle_->setChecked(false);
  settings_toggle_->setToolTip("Show or hide QoS and depth display settings");
  controls->addWidget(new QLabel("Topic", toolbar));
  controls->addWidget(topic_, 1);
  controls->addWidget(refresh);
  controls->addWidget(makeSeparator(toolbar));
  controls->addWidget(pause_);
  controls->addWidget(fit);
  controls->addWidget(save);
  controls->addWidget(makeSeparator(toolbar));
  controls->addWidget(settings_toggle_);
  layout->addWidget(toolbar);

  // Collapsible settings bar (QoS, Interpretation, Depth range)
  settings_panel_ = new QFrame(widget_);
  settings_panel_->setObjectName("settings_panel");
  auto * ranges = new QHBoxLayout(settings_panel_);
  ranges->setContentsMargins(8, 5, 8, 5);
  ranges->setSpacing(8);
  qos_ = new QComboBox(settings_panel_);
  qos_->setObjectName("qos");
  qos_->addItems({"Best Effort", "Reliable"});
  mode_ = new QComboBox(settings_panel_);
  mode_->setObjectName("mode");
  mode_->addItems({"Auto", "Image", "Depth"});
  automatic_ = new QCheckBox("Auto range", settings_panel_);
  automatic_->setObjectName("auto_range");
  automatic_->setChecked(true);
  minimum_ = new QDoubleSpinBox(settings_panel_);
  maximum_ = new QDoubleSpinBox(settings_panel_);
  minimum_->setObjectName("minimum");
  maximum_->setObjectName("maximum");
  for (auto * spin : {minimum_, maximum_}) {
    spin->setRange(-1000000, 1000000);
    spin->setDecimals(3);
    spin->setSuffix(" m");
    spin->setMaximumWidth(105);
    spin->setReadOnly(true);
  }
  maximum_->setValue(10);
  auto makeSettingLabel = [](const QString & text, QWidget * parent) {
    auto * label = new QLabel(text, parent);
    label->setTextInteractionFlags(Qt::TextSelectableByMouse | Qt::TextSelectableByKeyboard);
    label->setCursor(Qt::IBeamCursor);
    return label;
  };
  ranges->addWidget(makeSettingLabel("QoS", settings_panel_));
  ranges->addWidget(qos_);
  ranges->addWidget(makeSeparator(settings_panel_));
  ranges->addWidget(makeSettingLabel("Mode", settings_panel_));
  ranges->addWidget(mode_);
  ranges->addWidget(automatic_);
  ranges->addWidget(makeSettingLabel("Near", settings_panel_));
  ranges->addWidget(minimum_);
  ranges->addWidget(makeSettingLabel("Far", settings_panel_));
  ranges->addWidget(maximum_);
  ranges->addStretch();
  settings_panel_->setVisible(false);
  layout->addWidget(settings_panel_);

  // Main canvas and depth legend
  auto * image_layout = new QHBoxLayout();
  image_layout->setContentsMargins(0, 0, 0, 0);
  image_layout->setSpacing(0);
  canvas_ = new ImageCanvas(widget_);
  canvas_->setObjectName("canvas");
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
  status_layout->setSpacing(12);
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
  status_->setFixedHeight(row_height);
  pixel_->setFixedHeight(row_height);
  status_layout->addWidget(status_, 1);
  status_layout->addWidget(pixel_);
  layout->addWidget(status_bar);
  context.addWidget(widget_);
  reception_ = std::make_shared<Reception>();

  connect(settings_toggle_, &QPushButton::toggled, this, [this](bool checked) {
    settings_panel_->setVisible(checked);
    settings_toggle_->setText(checked ? "Settings ▴" : "Settings ▾");
  });

  connect(refresh, &QPushButton::clicked, this, [this]() {refreshTopics();});
  connect(topic_->lineEdit(), &QLineEdit::editingFinished, this, [this]() {changeTopic();});
  connect(topic_, QOverload<int>::of(&QComboBox::activated), this, [this](int) {changeTopic();});
  connect(qos_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) {subscribe();});
  connect(pause_, &QPushButton::toggled, this, [this](bool checked) {setPaused(checked);});
  connect(fit, &QPushButton::clicked, this, [this]() {canvas_->fitImage();});
  connect(save, &QPushButton::clicked, this, [this]() {saveImage();});
  connect(mode_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int index) {
    settings_.mode = static_cast<Mode>(index); render();
  });
  connect(automatic_, &QCheckBox::toggled, this, [this](bool checked) {
    if (!checked && !manual_initialized_) {
      double low = 0, high = 10;
      if (result_.valid && (result_.depth || result_.values.type() == CV_64F)) {
        low = result_.minimum; high = result_.maximum;
        if (low == high) {low = std::max(0.0, low - 0.5); high = std::max(low + 1.0, high + 0.5);}
      }
      const QSignalBlocker block_min(minimum_), block_max(maximum_);
      minimum_->setValue(low); maximum_->setValue(high);
      manual_initialized_ = true;
    }
    for (auto * spin : {minimum_, maximum_}) {
      spin->setReadOnly(checked);
      spin->style()->unpolish(spin);
      spin->style()->polish(spin);
    }
    updateRange();
  });
  connect(minimum_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this](double) {updateRange();});
  connect(maximum_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this](double) {updateRange();});
  canvas_->pixelChanged = [this](int x, int y) {showPixel(x, y);};
  timer_ = new QTimer(widget_);
  connect(timer_, &QTimer::timeout, this, [this]() {tick();});
  timer_->start(50);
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
  displayed_.reset(); result_ = ImageResult{};
  canvas_->setImage(QImage()); legend_->hide(); pixel_->clear();
  {
    const QSignalBlocker blocker(pause_);
    pause_->setChecked(false);
  }
  paused_ = false;
  updatePauseButton(pause_, false);
  mode_->setCurrentIndex(0);
  settings_.mode = Mode::Auto;
  subscribe();
}

void ImageView::subscribe()
{
  raw_sub_.reset(); compressed_sub_.reset();
  reception_ = std::make_shared<Reception>();
  subscription_error_.clear();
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
  rclcpp::SubscriptionOptions options;
  options.event_callbacks.incompatible_qos_callback = [state](rclcpp::QOSRequestedIncompatibleQoSInfo &) {
    std::lock_guard<std::mutex> lock(state->mutex); state->qos_error = true;
  };
  auto receive = [state](auto message) {
    const auto now = std::chrono::steady_clock::now();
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

void ImageView::tick()
{
  if (topic_name_.isEmpty()) {return;}
  if (!subscription_error_.isEmpty()) {setStatusText(status_, subscription_error_); return;}
  auto state = reception_;
  std::optional<Message> next;
  std::chrono::steady_clock::time_point last;
  double hz;
  double bytes_per_sec;
  bool incompatible;
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    if (!paused_ && state->pending) {next = std::move(state->pending); state->pending.reset();}
    last = state->last_received; hz = state->hz; bytes_per_sec = state->bytes_per_sec; incompatible = state->qos_error;
  }
  if (next) {displayed_ = std::move(next); render();}
  if (last.time_since_epoch().count() == 0) {
    setStatusText(status_, incompatible ? "QoS incompatible; change reliability" :
      paused_ ? "Paused | Waiting for image" : "Waiting for image");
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
  if (paused_) {states << "Paused";}
  if (incompatible) {states << "QoS incompatible; change reliability";}
  if (invalid_range_) {states << "Invalid range: near must be less than far; using previous range";}
  if (!result_.error.empty()) {states << "Decode failed: " + QString::fromStdString(result_.error);}
  if (elapsed > 2) {states << QString("Interrupted (%1 s since last image)").arg(elapsed, 0, 'f', 1);}
  if (result_.depth && !result_.valid && !result_.image.isNull()) {states << "No valid depth values";}
  if (states.isEmpty()) {states << "Live";}
  QString state_text = states.join(" | ");
  if (!result_.image.isNull()) {
    state_text += QString(" | %1 x %2 | %3 | %4 Hz | %5").arg(result_.image.width()).arg(result_.image.height())
      .arg(QString::fromStdString(result_.encoding)).arg(hz, 0, 'f', 1).arg(formatBandwidth(bytes_per_sec));
  }
  setStatusText(status_, state_text);
}

void ImageView::render()
{
  if (!displayed_) {return;}
  result_ = std::visit([this](const auto & message) {return process(*message, settings_);}, *displayed_);
  const QString suffix = result_.depth ? " m" : "";
  if (minimum_->suffix() != suffix) {
    minimum_->setSuffix(suffix);
    maximum_->setSuffix(suffix);
  }
  canvas_->setImage(result_.image, result_.values, result_.depth);
  const bool show_legend = hasLegend(result_);
  legend_->setVisible(show_legend);
  if (show_legend) {legend_->setResult(result_);}
}

void ImageView::updateRange()
{
  if (!automatic_->isChecked() && minimum_->value() >= maximum_->value()) {
    invalid_range_ = true;
    status_->setText("Invalid range: near must be less than far; using previous range");
    return;
  }
  invalid_range_ = false;
  settings_.automatic = automatic_->isChecked();
  if (!settings_.automatic) {settings_.minimum = minimum_->value(); settings_.maximum = maximum_->value();}
  render();
}

void ImageView::setPaused(bool paused)
{
  paused_ = paused;
  updatePauseButton(pause_, paused);
  if (!paused) {tick();}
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
  raw_sub_.reset(); compressed_sub_.reset(); reception_.reset();
}

void ImageView::saveSettings(qt_gui_cpp::Settings &, qt_gui_cpp::Settings & instance) const
{
  instance.setValue("topic", topic_name_);
  instance.setValue("mode", static_cast<int>(settings_.mode));
  instance.setValue("automatic", settings_.automatic);
  instance.setValue("minimum", settings_.minimum);
  instance.setValue("maximum", settings_.maximum);
  instance.setValue("manual_initialized", manual_initialized_);
}

void ImageView::restoreSettings(const qt_gui_cpp::Settings &, const qt_gui_cpp::Settings & instance)
{
  settings_.minimum = instance.value("minimum", 0.0).toDouble();
  settings_.maximum = instance.value("maximum", 10.0).toDouble();
  manual_initialized_ = instance.value("manual_initialized", false).toBool();
  {
    const QSignalBlocker b1(minimum_), b2(maximum_);
    minimum_->setValue(settings_.minimum); maximum_->setValue(settings_.maximum);
  }
  automatic_->setChecked(instance.value("automatic", true).toBool());
  topic_->setEditText(instance.value("topic", "").toString());
  changeTopic();
  const int saved_mode = std::clamp(instance.value("mode", 0).toInt(), 0, 2);
  mode_->setCurrentIndex(saved_mode);
  settings_.mode = static_cast<Mode>(saved_mode);
}
}

PLUGINLIB_EXPORT_CLASS(arc_rqt_plugins::ImageView, rqt_gui_cpp::Plugin)
