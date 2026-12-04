#include "image_view.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <QCheckBox>
#include <QComboBox>
#include <QDateTime>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QGraphicsPixmapItem>
#include <QGraphicsScene>
#include <QGraphicsView>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMouseEvent>
#include <QPainter>
#include <QPushButton>
#include <QRegularExpression>
#include <QSignalBlocker>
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
    setMouseTracking(true);
    setDragMode(QGraphicsView::ScrollHandDrag);
    setTransformationAnchor(QGraphicsView::AnchorUnderMouse);
    setMinimumSize(120, 100);
  }
  void setImage(const QImage & image)
  {
    const bool changed = item_->pixmap().size() != image.size();
    item_->setPixmap(QPixmap::fromImage(image));
    scene_.setSceneRect(item_->boundingRect());
    if (changed) {fitImage();}
    updatePixel();
  }
  void fitImage()
  {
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
    if (item_->pixmap().isNull()) {return;}
    fit_ = false;
    const double factor = event->angleDelta().y() > 0 ? 1.2 : 1.0 / 1.2;
    scale(factor, factor);
    updatePixel();
    event->accept();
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
  void updatePixel()
  {
    if (!hovering_ || !pixelChanged) {return;}
    const QPointF p = item_->mapFromScene(mapToScene(mouse_position_));
    pixelChanged(static_cast<int>(std::floor(p.x())), static_cast<int>(std::floor(p.y())));
  }
  QGraphicsScene scene_;
  QGraphicsPixmapItem * item_;
  bool fit_ = true;
  bool hovering_ = false;
  QPoint mouse_position_;
};

// The palette is a linear interpolation from red (near) to blue (far).
static QImage legendImage(const ImageResult & result, int height, int width = 125)
{
  height = std::max(height, 80);
  QImage image(width, height, QImage::Format_RGB888);
  image.fill(Qt::white);
  QPainter painter(&image);
  painter.setPen(Qt::black);
  if (!result.valid) {
    painter.drawText(image.rect().adjusted(4, 4, -4, -4), Qt::AlignCenter | Qt::TextWordWrap,
      QStringLiteral("No valid\ndepth values"));
    return image;
  }
  const int top = 20;
  const int bottom = height - 20;
  for (int y = top; y <= bottom; ++y) {
    const double t = static_cast<double>(y - top) / static_cast<double>(bottom - top);
    const int blue = result.minimum == result.maximum ? 128 : static_cast<int>(std::lround(t * 255));
    painter.setPen(QColor(255 - blue, 0, blue));
    painter.drawLine(5, y, 25, y);
  }
  painter.setPen(Qt::black);
  if (result.minimum == result.maximum) {
    painter.drawText(QRect(30, height / 2 - 12, width - 30, 24), Qt::AlignVCenter,
      QString::number(result.minimum, 'g', 5) + " m");
  } else {
    painter.drawText(QRect(30, 0, width - 30, 35), Qt::AlignVCenter,
      QString::number(result.minimum, 'g', 5) + " m");
    painter.drawText(QRect(30, height - 35, width - 30, 35), Qt::AlignVCenter,
      QString::number(result.maximum, 'g', 5) + " m");
  }
  return image;
}

class LegendWidget : public QWidget
{
public:
  explicit LegendWidget(QWidget * parent = nullptr) : QWidget(parent) {setFixedWidth(125);}
  void setResult(const ImageResult & result) {result_ = result; update();}
protected:
  void paintEvent(QPaintEvent *) override
  {
    QPainter painter(this);
    painter.drawImage(rect(), legendImage(result_, height()));
  }
private:
  ImageResult result_;
};

ImageView::ImageView() {setObjectName("arc_image_view");}

void ImageView::initPlugin(qt_gui_cpp::PluginContext & context)
{
  widget_ = new QWidget();
  widget_->setObjectName("arc_image_view");
  widget_->setWindowTitle("arc_image_view");
  auto * layout = new QVBoxLayout(widget_);
  auto * controls = new QHBoxLayout();
  topic_ = new QComboBox(widget_);
  topic_->setObjectName("topic");
  topic_->setEditable(true);
  topic_->setInsertPolicy(QComboBox::NoInsert);
  topic_->setMinimumContentsLength(20);
  auto * refresh = new QPushButton("Refresh", widget_);
  refresh->setObjectName("refresh");
  qos_ = new QComboBox(widget_);
  qos_->setObjectName("qos");
  qos_->addItems({"Best Effort", "Reliable"});
  pause_ = new QPushButton("Pause", widget_);
  pause_->setObjectName("pause");
  pause_->setCheckable(true);
  auto * fit = new QPushButton("Fit", widget_);
  fit->setObjectName("fit");
  auto * save = new QPushButton("Save", widget_);
  save->setObjectName("save");
  controls->addWidget(new QLabel("Topic", widget_));
  controls->addWidget(topic_, 1);
  controls->addWidget(refresh);
  controls->addWidget(qos_);
  controls->addWidget(pause_);
  controls->addWidget(fit);
  controls->addWidget(save);
  layout->addLayout(controls);
  auto * ranges = new QHBoxLayout();
  mode_ = new QComboBox(widget_);
  mode_->setObjectName("mode");
  mode_->addItems({"Auto", "Image", "Depth"});
  automatic_ = new QCheckBox("Auto range", widget_);
  automatic_->setObjectName("auto_range");
  automatic_->setChecked(true);
  minimum_ = new QDoubleSpinBox(widget_);
  maximum_ = new QDoubleSpinBox(widget_);
  minimum_->setObjectName("minimum");
  maximum_->setObjectName("maximum");
  for (auto * spin : {minimum_, maximum_}) {
    spin->setRange(-1000000, 1000000);
    spin->setDecimals(3);
    spin->setSuffix(" m");
    spin->setEnabled(false);
  }
  maximum_->setValue(10);
  ranges->addWidget(new QLabel("Interpretation", widget_));
  ranges->addWidget(mode_);
  ranges->addWidget(automatic_);
  ranges->addWidget(new QLabel("Near", widget_));
  ranges->addWidget(minimum_);
  ranges->addWidget(new QLabel("Far", widget_));
  ranges->addWidget(maximum_);
  ranges->addStretch();
  layout->addLayout(ranges);
  auto * image_layout = new QHBoxLayout();
  canvas_ = new ImageCanvas(widget_);
  canvas_->setObjectName("canvas");
  legend_ = new LegendWidget(widget_);
  legend_->setObjectName("legend");
  legend_->hide();
  image_layout->addWidget(canvas_, 1);
  image_layout->addWidget(legend_);
  layout->addLayout(image_layout, 1);
  pixel_ = new QLabel(widget_);
  pixel_->setObjectName("pixel");
  status_ = new QLabel("Select an image topic", widget_);
  status_->setObjectName("status");
  for (auto * label : {pixel_, status_}) {
    label->setFixedHeight(label->fontMetrics().height());
    label->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
  }
  layout->addWidget(pixel_);
  layout->addWidget(status_);
  context.addWidget(widget_);
  reception_ = std::make_shared<Reception>();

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
      if (result_.depth && result_.valid) {
        low = result_.minimum; high = result_.maximum;
        if (low == high) {low = std::max(0.0, low - 0.5); high = std::max(low + 1.0, high + 0.5);}
      }
      const QSignalBlocker block_min(minimum_), block_max(maximum_);
      minimum_->setValue(low); maximum_->setValue(high);
      manual_initialized_ = true;
    }
    minimum_->setEnabled(!checked); maximum_->setEnabled(!checked);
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
  pause_->setText("Pause");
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
      if (interval > 0) {state->hz = state->hz == 0 ? 1.0 / interval : 0.8 * state->hz + 0.2 / interval;}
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
  if (!subscription_error_.isEmpty()) {status_->setText(subscription_error_); return;}
  auto state = reception_;
  std::optional<Message> next;
  std::chrono::steady_clock::time_point last;
  double hz;
  bool incompatible;
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    if (!paused_ && state->pending) {next = std::move(state->pending); state->pending.reset();}
    last = state->last_received; hz = state->hz; incompatible = state->qos_error;
  }
  if (next) {displayed_ = std::move(next); render();}
  if (last.time_since_epoch().count() == 0) {
    status_->setText(incompatible ? "QoS incompatible; change reliability" :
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
    state_text += QString(" | %1 x %2 | %3 | %4 Hz").arg(result_.image.width()).arg(result_.image.height())
      .arg(QString::fromStdString(result_.encoding)).arg(hz, 0, 'f', 1);
  }
  status_->setText(state_text);
}

void ImageView::render()
{
  if (!displayed_) {return;}
  result_ = std::visit([this](const auto & message) {return process(*message, settings_);}, *displayed_);
  canvas_->setImage(result_.image);
  const bool show_legend = result_.depth && !result_.image.isNull();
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
  pause_->setText(paused ? "Resume" : "Pause");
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
  if (result_.image.isNull() || !result_.depth) {return result_.image.copy();}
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
}
}

PLUGINLIB_EXPORT_CLASS(arc_rqt_plugins::ImageView, rqt_gui_cpp::Plugin)
