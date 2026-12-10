#include "arc_image_view_node.h"

#include "lib/arc_image_view/frame_pipeline.h"
#include "lib/arc_image_view/image_canvas.h"
#include "lib/arc_image_view/image_subscriber.h"
#include "lib/arc_image_view/legend_widget.h"

#include "lib/arc_image_view/frame_pipeline.h"
#include "lib/arc_image_view/image_canvas.h"
#include "lib/arc_image_view/image_subscriber.h"
#include "lib/arc_image_view/legend_widget.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <QAbstractItemView>
#include <QAction>
#include <QApplication>
#include <QComboBox>
#include <QDateTime>
#include <QFileDialog>
#include <QFrame>
#include <QHBoxLayout>
#include <QIcon>
#include <QLabel>
#include <QLineEdit>
#include <QMenu>
#include <QPainter>
#include <QPalette>
#include <QPushButton>
#include <QRegularExpression>
#include <QSignalBlocker>
#include <QStyle>
#include <QStyleOptionFrame>
#include <QTimer>
#include <QVBoxLayout>
#include <pluginlib/class_list_macros.hpp>

namespace arc_rqt_plugins
{
namespace
{
class TopicComboBox : public QComboBox
{
public:
  using QComboBox::QComboBox;
  std::function<void()> beforePopup;

  void showPopup() override
  {
    if (beforePopup) {beforePopup();}
    QComboBox::showPopup();
  }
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

void updateTopicTooltip(QComboBox * combo, const QString & topic)
{
  const QString tip = topic.isEmpty() ?
    QStringLiteral("Image topic (select or enter and press Enter)") :
    QStringLiteral("Image topic: ") + topic;
  combo->setToolTip(tip);
  if (combo->lineEdit()) {combo->lineEdit()->setToolTip(tip);}
}

void updatePauseButton(QPushButton * button, bool paused)
{
  button->setIcon(paused ?
    QIcon::fromTheme("media-playback-start", button->style()->standardIcon(QStyle::SP_MediaPlay)) :
    QIcon::fromTheme("media-playback-pause", button->style()->standardIcon(QStyle::SP_MediaPause)));
  button->setToolTip(paused ? "Paused — click to resume" : "Live — click to pause");
}

QIcon makeModeIcon(bool grayscale)
{
  QPixmap pixmap(16, 16);
  pixmap.fill(Qt::transparent);
  QPainter painter(&pixmap);
  painter.setRenderHint(QPainter::Antialiasing, true);
  QLinearGradient grad(2, 14, 14, 2);
  if (grayscale) {
    grad.setColorAt(0.0, QColor(25, 25, 25));
    grad.setColorAt(0.5, QColor(135, 135, 135));
    grad.setColorAt(1.0, QColor(242, 242, 242));
  } else {
    grad.setColorAt(0.0, depthColor(0));
    grad.setColorAt(0.35, depthColor(90));
    grad.setColorAt(0.65, depthColor(170));
    grad.setColorAt(1.0, depthColor(255));
  }
  painter.setPen(QPen(QColor(120, 120, 120, 180), 1));
  painter.setBrush(grad);
  painter.drawRoundedRect(QRectF(1.5, 1.5, 13.0, 13.0), 3.0, 3.0);
  return QIcon(pixmap);
}

void updateModeButton(QPushButton * button, bool grayscale)
{
  button->setIcon(makeModeIcon(grayscale));
  button->setToolTip(grayscale ?
    "Grayscale — click to switch to colorized depth" :
    "Colorized depth — click to switch to grayscale");
}

QIcon makeAutoRangeIcon(bool automatic, const QPalette & palette)
{
  QPixmap pixmap(16, 16);
  pixmap.fill(Qt::transparent);
  QPainter painter(&pixmap);
  painter.setRenderHint(QPainter::Antialiasing, true);
  if (automatic) {
    const QColor color = palette.color(QPalette::Highlight);
    painter.setPen(QPen(color, 1.5, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    // Top and bottom bounds
    painter.drawLine(QPointF(3.0, 2.5), QPointF(13.0, 2.5));
    painter.drawLine(QPointF(3.0, 13.5), QPointF(13.0, 13.5));
    // Vertical double-headed arrow
    painter.drawLine(QPointF(8.0, 4.5), QPointF(8.0, 11.5));
    painter.drawLine(QPointF(5.5, 6.8), QPointF(8.0, 4.3));
    painter.drawLine(QPointF(10.5, 6.8), QPointF(8.0, 4.3));
    painter.drawLine(QPointF(5.5, 9.2), QPointF(8.0, 11.7));
    painter.drawLine(QPointF(10.5, 9.2), QPointF(8.0, 11.7));
  } else {
    const QColor color = palette.color(QPalette::ButtonText);
    painter.setPen(QPen(color, 1.4, Qt::SolidLine, Qt::RoundCap));
    painter.drawLine(QPointF(2.5, 5.0), QPointF(13.5, 5.0));
    painter.drawLine(QPointF(2.5, 11.0), QPointF(13.5, 11.0));
    painter.setBrush(color);
    painter.drawEllipse(QPointF(10.0, 5.0), 2.1, 2.1);
    painter.drawEllipse(QPointF(6.0, 11.0), 2.1, 2.1);
  }
  return QIcon(pixmap);
}

void updateAutoRangeButton(QPushButton * button, bool automatic)
{
  button->setIcon(makeAutoRangeIcon(automatic, button->palette()));
  button->setToolTip(automatic ?
    "Auto range — click to switch to manual range" :
    "Manual range — click to switch to auto range");
}

void setStatusText(QLabel * label, const QString & text)
{
  if (label->text() == text) {return;}
  if (label->hasSelectedText() ||
    (QApplication::mouseButtons() != Qt::NoButton && label->underMouse()))
  {
    return;
  }
  label->setText(text);
}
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
    "#settings_panel QPushButton { padding: 2px 8px; }"
    "#settings_panel QPushButton[iconOnly=\"true\"] { padding: 2px 6px; }");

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
  auto * topic_combo = new TopicComboBox(toolbar);
  topic_combo->beforePopup = [this]() {refreshTopics();};
  topic_ = topic_combo;
  topic_->setObjectName("topic");
  topic_->setEditable(true);
  topic_->setLineEdit(new ElidingLineEdit(topic_));
  topic_->setInsertPolicy(QComboBox::NoInsert);
  topic_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
  topic_->setMinimumContentsLength(10);
  if (topic_->view()) {topic_->view()->setTextElideMode(Qt::ElideMiddle);}
  if (topic_->lineEdit()) {topic_->lineEdit()->setPlaceholderText("Select or enter image topic...");}
  updateTopicTooltip(topic_, {});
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
  settings_toggle_ = new QPushButton(toolbar);
  settings_toggle_->setObjectName("settings_toggle");
  settings_toggle_->setProperty("iconOnly", true);
  settings_toggle_->setCheckable(true);
  settings_toggle_->setChecked(false);
  settings_toggle_->setIcon(QIcon::fromTheme(
    "preferences-system", widget_->style()->standardIcon(QStyle::SP_FileDialogDetailedView)));
  settings_toggle_->setToolTip("Show settings");
  controls->addWidget(topic_, 1);
  controls->addWidget(makeSeparator(toolbar));
  controls->addWidget(fit);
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
  mode_ = new QPushButton(settings_panel_);
  mode_->setObjectName("mode");
  mode_->setProperty("iconOnly", true);
  mode_->setCheckable(true);
  mode_->setChecked(false);
  updateModeButton(mode_, false);
  automatic_ = new QPushButton(settings_panel_);
  automatic_->setObjectName("auto_range");
  automatic_->setProperty("iconOnly", true);
  automatic_->setCheckable(true);
  automatic_->setChecked(true);
  updateAutoRangeButton(automatic_, true);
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
  numeric_layout->addWidget(mode_);
  numeric_layout->addWidget(automatic_);
  ranges->addWidget(numeric_controls_);
  ranges->addStretch();
  auto * reset_settings = new QPushButton("Reset", settings_panel_);
  reset_settings->setObjectName("reset_settings");
  reset_settings->setIcon(QIcon::fromTheme(
    "edit-undo", widget_->style()->standardIcon(QStyle::SP_DialogResetButton)));
  reset_settings->setToolTip("Reset settings to defaults");
  ranges->addWidget(reset_settings);
  settings_panel_->setVisible(false);
  layout->addWidget(settings_panel_);

  // Main canvas and depth legend
  auto * image_layout = new QHBoxLayout();
  image_layout->setContentsMargins(0, 0, 0, 0);
  image_layout->setSpacing(0);
  canvas_ = new ImageCanvas(widget_);
  canvas_->setObjectName("canvas");
  auto * save_action = new QAction(
    QIcon::fromTheme("document-save", widget_->style()->standardIcon(QStyle::SP_DialogSaveButton)),
    "Save image...", canvas_);
  save_action->setObjectName("save");
  canvas_->setContextMenuPolicy(Qt::CustomContextMenu);
  connect(save_action, &QAction::triggered, this, [this]() {saveImage();});
  connect(canvas_, &QWidget::customContextMenuRequested, this,
    [this, save_action](const QPoint & pos) {
      save_action->setEnabled(!result_.image.isNull());
      QMenu menu(canvas_);
      menu.addAction(save_action);
      menu.exec(canvas_->mapToGlobal(pos));
    });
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

  subscriber_ = std::make_unique<ImageSubscriber>(node_);
  pipeline_ = std::make_shared<FramePipeline>([this]() {
    if (widget_) {
      QMetaObject::invokeMethod(widget_, [this]() {presentReady();}, Qt::QueuedConnection);
    }
  });
  canvas_->setWorkerCpuProvider([pipeline = pipeline_]() {
    return pipeline ? pipeline->workerCpuSeconds() : 0.0;
  });

  connect(settings_toggle_, &QPushButton::toggled, this, [this](bool checked) {
    settings_panel_->setVisible(checked);
    settings_toggle_->setToolTip(checked ? "Hide settings" : "Show settings");
  });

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
  connect(reset_settings, &QPushButton::clicked, this, [this, rotate]() {
    const bool qos_changed = qos_->currentIndex() != 0;
    {
      const QSignalBlocker block_qos(qos_);
      const QSignalBlocker block_mode(mode_);
      const QSignalBlocker block_auto(automatic_);
      qos_->setCurrentIndex(0);
      mode_->setChecked(false);
      automatic_->setChecked(true);
    }
    updateModeButton(mode_, false);
    updateAutoRangeButton(automatic_, true);
    rotation_ = 0;
    rotate->setText(QStringLiteral("0°"));
    rotate->setToolTip(QStringLiteral("Rotate 90° clockwise (0°)"));
    settings_ = Settings{};
    manual_initialized_ = false;
    legend_->resetTrack();
    syncPipelineSettings();
    if (qos_changed && !topic_name_.isEmpty()) {
      subscribe();
    }
    render();
    updateStatus();
  });
  connect(mode_, &QPushButton::toggled, this, [this](bool grayscale) {
    const Mode previous = settings_.mode;
    settings_.mode = grayscale ? Mode::Image : Mode::Auto;
    updateModeButton(mode_, grayscale);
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
  connect(automatic_, &QPushButton::toggled, this, [this](bool checked) {
    if (!checked && !manual_initialized_) {
      double low = 0, high = 10;
      if (result_.valid && (result_.depth || result_.values.type() == CV_64F)) {
        low = result_.minimum;
        high = result_.maximum;
        if (low == high) {low = std::max(0.0, low - 0.5); high = std::max(low + 1.0, high + 0.5);}
      }
      settings_.minimum = low;
      settings_.maximum = high;
      manual_initialized_ = true;
    }
    settings_.automatic = checked;
    updateAutoRangeButton(automatic_, checked);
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
    updateAutoRangeButton(automatic_, false);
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
  for (const auto & topic : ImageSubscriber::listImageTopics(node_)) {
    topic_->addItem(QString::fromStdString(topic));
  }
  topic_->setEditText(current);
}

void ImageView::changeTopic()
{
  const QString selected = topic_->currentText().trimmed();
  if (selected == topic_name_) {return;}
  topic_name_ = selected;
  updateTopicTooltip(topic_, topic_name_);
  displayed_.reset();
  result_ = ImageResult{};
  canvas_->resetBenchmark();
  canvas_->setImage(QImage());
  legend_->resetTrack();
  legend_->hide();
  pixel_->clear();
  numeric_controls_->setVisible(true);
  {
    const QSignalBlocker blocker(pause_);
    pause_->setChecked(false);
  }
  paused_ = false;
  has_displayed_status_ = false;
  updatePauseButton(pause_, false);
  {
    const QSignalBlocker block_mode(mode_);
    mode_->setChecked(false);
  }
  updateModeButton(mode_, false);
  settings_.mode = Mode::Auto;
  syncPipelineSettings();
  subscribe();
}

void ImageView::subscribe()
{
  has_displayed_status_ = false;
  const uint64_t sub_generation = pipeline_ ?
    pipeline_->resetGeneration(settings_, rotation_, paused_) : 0;
  if (!subscriber_) {return;}

  auto pipeline = pipeline_;
  const bool reliable = qos_->currentIndex() != 0;
  const SubscribeResult res = subscriber_->subscribe(
    topic_name_, reliable,
    [pipeline, sub_generation](ImageMessage message) {
      if (pipeline) {pipeline->submit(std::move(message), sub_generation);}
    });

  switch (res.status) {
    case SubscribeStatus::Empty:
      status_->setText("Select an image topic");
      break;
    case SubscribeStatus::WaitingForPublisher:
      status_->setText("Waiting for image publisher");
      break;
    case SubscribeStatus::Subscribed:
      status_->setText("Waiting for image");
      break;
    case SubscribeStatus::Error:
      status_->setText(res.error);
      break;
  }
}

void ImageView::presentReady()
{
  if (!pipeline_) {return;}
  auto frame = pipeline_->takeReady(paused_);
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
  pipeline_->updateConfig(settings_, rotation_, paused_, drop_ready);
}

void ImageView::tick()
{
  updateStatus();
}

void ImageView::updateStatus()
{
  if (topic_name_.isEmpty() || !subscriber_) {return;}
  if (!subscriber_->subscriptionError().isEmpty()) {
    setStatusText(status_, subscriber_->subscriptionError());
    return;
  }
  const StreamStats s = subscriber_->stats();
  if (!s.has_received) {
    setStatusText(status_, s.qos_error ? "QoS incompatible; change reliability" : "Waiting for image");
    if (subscriber_->pollPublisherChanged()) {subscribe();}
    return;
  }
  QStringList states;
  if (s.qos_error) {states << "QoS incompatible; change reliability";}
  if (!result_.error.empty()) {states << "Decode failed: " + QString::fromStdString(result_.error);}
  if (s.elapsed_sec > 2.0) {
    states << QString("Interrupted (%1 s since last image)").arg(s.elapsed_sec, 0, 'f', 1);
  }
  if (result_.depth && !result_.valid && !result_.image.isNull()) {states << "No valid depth values";}
  if (!result_.image.isNull()) {
    states << QString("%1 x %2 | %3 | %4 Hz | %5")
      .arg(result_.image.width())
      .arg(result_.image.height())
      .arg(QString::fromStdString(result_.encoding))
      .arg(s.hz, 0, 'f', 1)
      .arg(ImageSubscriber::formatBandwidth(s.bytes_per_sec));
  }
  setStatusText(status_, states.join(" | "));
}

void ImageView::render()
{
  if (!displayed_) {return;}
  result_ = FramePipeline::processFrame(*displayed_, settings_, rotation_);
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
  if (!paused && subscriber_ && pipeline_) {
    if (auto latest = subscriber_->takePending()) {
      pipeline_->submitLatest(std::move(*latest));
    }
  }
}

void ImageView::showPixel(int x, int y)
{
  if (x < 0 || y < 0 || x >= result_.image.width() || y >= result_.image.height() || result_.values.empty()) {
    pixel_->clear();
    return;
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
  if (timer_) {
    timer_->stop();
    timer_ = nullptr;
  }
  if (subscriber_) {subscriber_->unsubscribe();}
  if (pipeline_) {pipeline_->stop();}
  subscriber_.reset();
  pipeline_.reset();
  widget_ = nullptr;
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
  const bool saved_auto = instance.value("automatic", true).toBool();
  automatic_->setChecked(saved_auto);
  updateAutoRangeButton(automatic_, saved_auto);
  topic_->setEditText(instance.value("topic", "").toString());
  changeTopic();
  const bool grayscale = instance.value("mode", 0).toInt() == static_cast<int>(Mode::Image);
  {
    const QSignalBlocker block_mode(mode_);
    mode_->setChecked(grayscale);
  }
  updateModeButton(mode_, grayscale);
  settings_.mode = grayscale ? Mode::Image : Mode::Auto;
  syncPipelineSettings(false);
  legend_->setState(result_, settings_);
}
}

PLUGINLIB_EXPORT_CLASS(arc_rqt_plugins::ImageView, rqt_gui_cpp::Plugin)
