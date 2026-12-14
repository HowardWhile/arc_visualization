#include <gtest/gtest.h>
#include <QAction>
#include <QApplication>
#include <QComboBox>
#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QGraphicsPixmapItem>
#include <QGraphicsScene>
#include <QGraphicsView>
#include <QLabel>
#include <QLineEdit>
#include <QMouseEvent>
#include <QMessageBox>
#include <QPointer>
#include <QPushButton>
#include <QScrollBar>
#include <QTest>
#include <QTemporaryDir>
#include <QTimer>
#include <QWheelEvent>
#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/imgcodecs.hpp>
#include "arc_image_view_node.h"

class TestContext : public QObject
{
  Q_OBJECT
public:
  QWidget * widget = nullptr;
  Q_INVOKABLE void add_widget(QWidget * value) {widget = value;}
};

class TestSettings : public QObject
{
  Q_OBJECT
public:
  QMap<QString, QVariant> data;
  Q_INVOKABLE void set_value(const QString & key, const QVariant & value) {data[key] = value;}
  Q_INVOKABLE QVariant value(const QString & key, const QVariant & fallback) const {return data.value(key, fallback);}
};

class ImageViewIntegration : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    static int argc = 1;
    static char name[] = "image_view_test";
    static char * argv[] = {name, nullptr};
    if (!QApplication::instance()) {app = new QApplication(argc, argv);}
    if (!rclcpp::ok()) {rclcpp::init(argc, argv);}
  }
  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("image_view_integration");
    plugin = std::make_unique<arc_rqt_plugins::ImageView>();
    plugin->passInNode(node);
    qt_gui_cpp::PluginContext context(&proxy, 1, {});
    plugin->initPlugin(context);
    ASSERT_NE(proxy.widget, nullptr);
    proxy.widget->show();
    pub = node->create_publisher<sensor_msgs::msg::Image>("/image_view_test", rclcpp::QoS(1));
    auto * topics = proxy.widget->findChild<QComboBox *>("topic");
    ASSERT_NE(topics, nullptr);
    topics->setEditText("/image_view_test");
    QMetaObject::invokeMethod(topics->lineEdit(), "editingFinished");
    pump(500);
  }
  void TearDown() override
  {
    plugin->shutdownPlugin();
    delete proxy.widget;
    plugin.reset();
    pub.reset(); node.reset();
  }
  void pump(int milliseconds)
  {
    for (int i = 0; i < milliseconds / 10; ++i) {
      rclcpp::spin_some(node);
      QApplication::processEvents();
      QTest::qWait(10);
    }
  }
  void publish(uint16_t first, uint16_t second)
  {
    cv::Mat values = (cv::Mat_<uint16_t>(1, 2) << first, second);
    auto message = cv_bridge::CvImage(std_msgs::msg::Header(), "16UC1", values).toImageMsg();
    for (int i = 0; i < 5; ++i) {pub->publish(*message); pump(50);}
  }
  QColor pixel(int x, QWidget * widget = nullptr)
  {
    auto * view = (widget ? widget : proxy.widget)->findChild<QGraphicsView *>("canvas");
    if (!view || view->scene()->items().empty()) {return {};}
    auto * item = qgraphicsitem_cast<QGraphicsPixmapItem *>(view->scene()->items().first());
    if (!item || item->pixmap().isNull()) {return {};}
    return item->pixmap().toImage().pixelColor(x, 0);
  }
  static QApplication * app;
  TestContext proxy;
  rclcpp::Node::SharedPtr node;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub;
  std::unique_ptr<arc_rqt_plugins::ImageView> plugin;
};
QApplication * ImageViewIntegration::app = nullptr;

TEST_F(ImageViewIntegration, PausingKeepsFrameAndResumeShowsNewest)
{
  publish(1000, 2000);
  ASSERT_EQ(pixel(0), arc_rqt_plugins::depthColor(0));
  auto * pause = proxy.widget->findChild<QPushButton *>("pause");
  ASSERT_NE(pause, nullptr);
  pause->click();
  publish(3000, 1000);
  EXPECT_EQ(pixel(0), arc_rqt_plugins::depthColor(0));
  pause->click();
  pump(200);
  EXPECT_EQ(pixel(0), arc_rqt_plugins::depthColor(255));
}

TEST_F(ImageViewIntegration, PausedRangeChangesRecolorFrozenFrame)
{
  publish(1000, 2000);
  proxy.widget->findChild<QPushButton *>("pause")->click();
  publish(3000, 1000);
  auto * legend = proxy.widget->findChild<QWidget *>("legend");
  ASSERT_NE(legend, nullptr);
  ASSERT_TRUE(legend->isVisible());
  const QColor before = pixel(0);
  // Drag the bottom (min) handle upward on the legend to raise minimum above 1.0.
  const QPoint bottom(25, std::max(legend->height() - 24, 78));
  const QPoint dragged(25, std::max(legend->height() / 2, 50));
  QMouseEvent press(QEvent::MouseButtonPress, bottom, legend->mapToGlobal(bottom),
    Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
  QMouseEvent move(QEvent::MouseMove, dragged, legend->mapToGlobal(dragged),
    Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
  QMouseEvent release(QEvent::MouseButtonRelease, dragged, legend->mapToGlobal(dragged),
    Qt::LeftButton, Qt::NoButton, Qt::NoModifier);
  QApplication::sendEvent(legend, &press);
  QApplication::sendEvent(legend, &move);
  QApplication::sendEvent(legend, &release);
  QApplication::processEvents();
  EXPECT_FALSE(proxy.widget->findChild<QPushButton *>("auto_range")->isChecked());
  EXPECT_GT(legend->property("minimum").toDouble(), 1.0);
  EXPECT_EQ(pixel(0), before);
  // Now drag the min handle back down to the bottom of the track so minimum < 1.0 and pixel(0) changes color.
  QMouseEvent press2(QEvent::MouseButtonPress, dragged, legend->mapToGlobal(dragged),
    Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
  QMouseEvent move2(QEvent::MouseMove, bottom, legend->mapToGlobal(bottom),
    Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
  QMouseEvent release2(QEvent::MouseButtonRelease, bottom, legend->mapToGlobal(bottom),
    Qt::LeftButton, Qt::NoButton, Qt::NoModifier);
  QApplication::sendEvent(legend, &press2);
  QApplication::sendEvent(legend, &move2);
  QApplication::sendEvent(legend, &release2);
  QApplication::processEvents();
  EXPECT_LT(legend->property("minimum").toDouble(), 1.0);
  EXPECT_NE(pixel(0), before);
  proxy.widget->findChild<QPushButton *>("pause")->click();
  pump(100);
  EXPECT_EQ(pixel(0), arc_rqt_plugins::depthColor(255));
}

TEST_F(ImageViewIntegration, SwitchingTopicClearsImageAndUnpauses)
{
  publish(1000, 2000);
  proxy.widget->findChild<QPushButton *>("pause")->click();
  publish(3000, 1000);
  auto * topic = proxy.widget->findChild<QComboBox *>("topic");
  topic->setEditText("/not_yet_published");
  QMetaObject::invokeMethod(topic->lineEdit(), "editingFinished");
  pump(100);
  EXPECT_FALSE(pixel(0).isValid());
  EXPECT_FALSE(proxy.widget->findChild<QPushButton *>("pause")->isChecked());
  EXPECT_TRUE(proxy.widget->findChild<QLabel *>("status")->text().contains("Waiting"));
}

TEST_F(ImageViewIntegration, InterruptedSourceRetainsFrameAndRecovers)
{
  publish(1000, 2000);
  pump(2200);
  EXPECT_EQ(pixel(0), arc_rqt_plugins::depthColor(0));
  EXPECT_TRUE(proxy.widget->findChild<QLabel *>("status")->text().contains("Interrupted"));
  publish(3000, 1000);
  EXPECT_EQ(pixel(0), arc_rqt_plugins::depthColor(255));
  const QString recovered = proxy.widget->findChild<QLabel *>("status")->text();
  EXPECT_FALSE(recovered.contains("Interrupted"));
  EXPECT_TRUE(recovered.contains("16UC1"));
}

TEST_F(ImageViewIntegration, SavePreservesFullResolutionAndAddsDepthLegend)
{
  publish(1000, 2000);
  QTemporaryDir dir;
  ASSERT_TRUE(dir.isValid());
  const QString path = dir.filePath("depth.png");
  QTimer::singleShot(100, [path]() {
    auto * dialog = qobject_cast<QFileDialog *>(QApplication::activeModalWidget());
    ASSERT_NE(dialog, nullptr);
    dialog->setDirectory(QFileInfo(path).absolutePath());
    auto * filename = dialog->findChild<QLineEdit *>("fileNameEdit");
    ASSERT_NE(filename, nullptr);
    filename->setText(QFileInfo(path).fileName());
    QMetaObject::invokeMethod(dialog, "accept", Qt::QueuedConnection);
  });
  proxy.widget->findChild<QAction *>("save")->trigger();
  SCOPED_TRACE(dir.path().toStdString() + ": " + QDir(dir.path()).entryList(QDir::Files).join(", ").toStdString());
  const QImage saved(path);
  ASSERT_FALSE(saved.isNull());
  EXPECT_EQ(saved.width(), 127);
  EXPECT_GE(saved.height(), 1);
  EXPECT_EQ(saved.pixelColor(0, 0), arc_rqt_plugins::depthColor(0));
  EXPECT_EQ(saved.pixelColor(1, 0), arc_rqt_plugins::depthColor(255));
}

TEST_F(ImageViewIntegration, MultiplePanelsAreIndependent)
{
  TestContext other_proxy;
  arc_rqt_plugins::ImageView other;
  other.passInNode(node);
  qt_gui_cpp::PluginContext context(&other_proxy, 2, {});
  other.initPlugin(context);
  ASSERT_NE(other_proxy.widget, nullptr);
  other_proxy.widget->show();
  auto * other_topic = other_proxy.widget->findChild<QComboBox *>("topic");
  ASSERT_TRUE(other_topic->currentText().isEmpty());
  other_topic->setEditText("/image_view_test");
  QMetaObject::invokeMethod(other_topic->lineEdit(), "editingFinished");
  pump(400);
  publish(1000, 2000);
  ASSERT_EQ(pixel(0, other_proxy.widget), arc_rqt_plugins::depthColor(0));
  proxy.widget->findChild<QPushButton *>("pause")->click();
  publish(3000, 1000);
  EXPECT_EQ(pixel(0), arc_rqt_plugins::depthColor(0));
  EXPECT_EQ(pixel(0, other_proxy.widget), arc_rqt_plugins::depthColor(255));
  plugin->shutdownPlugin();
  publish(1000, 3000);
  EXPECT_EQ(pixel(0, other_proxy.widget), arc_rqt_plugins::depthColor(0));
  other.shutdownPlugin();
  delete other_proxy.widget;
}

TEST_F(ImageViewIntegration, UnsupportedEncodingClearsPreviousImage)
{
  publish(1000, 2000);
  ASSERT_TRUE(pixel(0).isValid());
  sensor_msgs::msg::Image bad;
  bad.width = 1; bad.height = 1; bad.step = 1;
  bad.encoding = "unknown_encoding";
  bad.data = {0};
  for (int i = 0; i < 5; ++i) {pub->publish(bad); pump(50);}
  EXPECT_FALSE(pixel(0).isValid());
  const QString status = proxy.widget->findChild<QLabel *>("status")->text();
  EXPECT_TRUE(status.contains("Decode failed"));
  EXPECT_TRUE(status.contains("unknown_encoding"));
  pump(2200);
  const QString interrupted = proxy.widget->findChild<QLabel *>("status")->text();
  EXPECT_TRUE(interrupted.contains("Decode failed"));
  EXPECT_TRUE(interrupted.contains("Interrupted"));
}

TEST_F(ImageViewIntegration, ReportsIncompatibleReliability)
{
  auto best_effort = node->create_publisher<sensor_msgs::msg::Image>(
    "/image_view_best_effort", rclcpp::QoS(1).best_effort());
  auto * topic = proxy.widget->findChild<QComboBox *>("topic");
  auto * qos = proxy.widget->findChild<QComboBox *>("qos");
  qos->setCurrentIndex(1);
  topic->setEditText("/image_view_best_effort");
  QMetaObject::invokeMethod(topic->lineEdit(), "editingFinished");
  pump(1500);
  EXPECT_TRUE(proxy.widget->findChild<QLabel *>("status")->text().contains("QoS incompatible"));
  qos->setCurrentIndex(0);
  pump(300);
  cv::Mat values = (cv::Mat_<uint16_t>(1, 2) << 1000, 2000);
  auto message = cv_bridge::CvImage(std_msgs::msg::Header(), "16UC1", values).toImageMsg();
  for (int i = 0; i < 5; ++i) {best_effort->publish(*message); pump(50);}
  EXPECT_EQ(pixel(0), arc_rqt_plugins::depthColor(0));
}

TEST_F(ImageViewIntegration, PixelCoordinatesFollowZoomAndFit)
{
  publish(1000, 2000);
  auto * view = proxy.widget->findChild<QGraphicsView *>("canvas");
  auto * label = proxy.widget->findChild<QLabel *>("pixel");
  ASSERT_NE(view, nullptr);
  const double initial_scale = view->transform().m11();
  const QPoint center = view->viewport()->rect().center();
  QWheelEvent wheel(QPointF(center), QPointF(view->viewport()->mapToGlobal(center)),
    QPoint(), QPoint(0, 120), Qt::NoButton, Qt::NoModifier, Qt::NoScrollPhase, false);
  QApplication::sendEvent(view->viewport(), &wheel);
  EXPECT_GT(view->transform().m11(), initial_scale);
  view->scale(3, 3);
  QPoint pos = view->mapFromScene(QPointF(1.25, 0.5));
  QTest::mouseMove(view->viewport(), pos);
  QApplication::processEvents();
  EXPECT_TRUE(label->text().contains("(1, 0): 2 m")) << label->text().toStdString();
  proxy.widget->findChild<QPushButton *>("fit")->click();
  pump(450);
  const QRect fitted = view->mapFromScene(view->sceneRect()).boundingRect();
  EXPECT_LE(fitted.width(), view->viewport()->width());
  EXPECT_LE(fitted.height(), view->viewport()->height());
}

TEST_F(ImageViewIntegration, StationaryHoverUpdatesWithFramesWithoutResizingView)
{
  publish(1000, 2000);
  auto * view = proxy.widget->findChild<QGraphicsView *>("canvas");
  auto * label = proxy.widget->findChild<QLabel *>("pixel");
  ASSERT_NE(view, nullptr);
  ASSERT_NE(label, nullptr);
  QApplication::processEvents();
  const QSize before = view->viewport()->size();
  const QPoint pos = view->mapFromScene(QPointF(0.5, 0.5));
  QTest::mouseMove(view->viewport(), pos);
  pump(100);
  ASSERT_TRUE(label->text().contains("(0, 0): 1 m")) << label->text().toStdString();
  EXPECT_EQ(view->viewport()->size(), before);
  publish(3000, 1000);
  EXPECT_TRUE(label->text().contains("(0, 0): 3 m")) << label->text().toStdString();
  EXPECT_EQ(view->viewport()->size(), before);
  proxy.widget->findChild<QPushButton *>("pause")->click();
  proxy.widget->findChild<QPushButton *>("auto_range")->setChecked(false);
  EXPECT_TRUE(label->text().contains("(0, 0): 3 m")) << label->text().toStdString();
  EXPECT_EQ(view->viewport()->size(), before);
}

TEST_F(ImageViewIntegration, DragPansZoomedImage)
{
  publish(1000, 2000);
  auto * view = proxy.widget->findChild<QGraphicsView *>("canvas");
  view->scale(4, 4);
  auto * scrollbar = view->horizontalScrollBar();
  ASSERT_GT(scrollbar->maximum(), scrollbar->minimum());
  scrollbar->setValue((scrollbar->minimum() + scrollbar->maximum()) / 2);
  const int before = scrollbar->value();
  const QPoint from = view->viewport()->rect().center();
  const QPoint to = from + QPoint(40, 0);
  QMouseEvent press(QEvent::MouseButtonPress, from, view->viewport()->mapToGlobal(from),
    Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
  QMouseEvent move(QEvent::MouseMove, to, view->viewport()->mapToGlobal(to),
    Qt::NoButton, Qt::LeftButton, Qt::NoModifier);
  QMouseEvent release(QEvent::MouseButtonRelease, to, view->viewport()->mapToGlobal(to),
    Qt::LeftButton, Qt::NoButton, Qt::NoModifier);
  QApplication::sendEvent(view->viewport(), &press);
  QApplication::sendEvent(view->viewport(), &move);
  QApplication::sendEvent(view->viewport(), &release);
  EXPECT_NE(scrollbar->value(), before);
}

TEST_F(ImageViewIntegration, SaveFormatsAndPausedZoomDoNotCrop)
{
  cv::Mat image(100, 100, CV_16UC1, cv::Scalar(1000));
  image.colRange(50, 100).setTo(2000);
  auto frame = cv_bridge::CvImage(std_msgs::msg::Header(), "16UC1", image).toImageMsg();
  for (int i = 0; i < 5; ++i) {pub->publish(*frame); pump(50);}
  proxy.widget->findChild<QPushButton *>("pause")->click();
  publish(3000, 1000);
  proxy.widget->findChild<QGraphicsView *>("canvas")->scale(3, 3);
  QTemporaryDir dir;
  ASSERT_TRUE(dir.isValid());
  for (const auto & entry : {std::make_pair(QString("BMP image (*.bmp)"), QString("bmp")),
      std::make_pair(QString("JPEG image (*.jpg *.jpeg)"), QString("jpg"))}) {
    const QString base = dir.filePath("snapshot");
    QTimer::singleShot(100, [base, entry]() {
      auto * dialog = qobject_cast<QFileDialog *>(QApplication::activeModalWidget());
      ASSERT_NE(dialog, nullptr);
      dialog->selectNameFilter(entry.first);
      QMetaObject::invokeMethod(dialog, "filterSelected", Q_ARG(QString, entry.first));
      dialog->setDirectory(QFileInfo(base).absolutePath());
      auto * filename = dialog->findChild<QLineEdit *>("fileNameEdit");
      ASSERT_NE(filename, nullptr);
      filename->setText(QFileInfo(base).fileName());
      QMetaObject::invokeMethod(dialog, "accept", Qt::QueuedConnection);
    });
    proxy.widget->findChild<QAction *>("save")->trigger();
    const QImage saved(base + "." + entry.second);
    ASSERT_FALSE(saved.isNull()) << entry.second.toStdString();
    EXPECT_EQ(saved.size(), QSize(225, 100));
    const QColor near = saved.pixelColor(20, 50), far = saved.pixelColor(80, 50);
    const int tolerance = entry.second == "bmp" ? 0 : 8;
    EXPECT_NEAR(near.red(), 255, tolerance);
    EXPECT_NEAR(near.green(), 0, tolerance);
    EXPECT_NEAR(near.blue(), 0, tolerance);
    EXPECT_NEAR(far.red(), 0, tolerance);
    EXPECT_NEAR(far.green(), 0, tolerance);
    EXPECT_NEAR(far.blue(), 255, tolerance);
  }
}

TEST_F(ImageViewIntegration, ExistingFileRequiresOverwriteConfirmation)
{
  publish(1000, 2000);
  QTemporaryDir dir;
  ASSERT_TRUE(dir.isValid());
  const QString path = dir.filePath("existing.png");
  QImage original(1, 1, QImage::Format_RGB888);
  original.fill(Qt::green);
  ASSERT_TRUE(original.save(path));
  bool confirmed = false;
  QTimer::singleShot(100, [path, &confirmed]() {
    auto * dialog = qobject_cast<QFileDialog *>(QApplication::activeModalWidget());
    ASSERT_NE(dialog, nullptr);
    dialog->setDirectory(QFileInfo(path).absolutePath());
    auto * filename = dialog->findChild<QLineEdit *>("fileNameEdit");
    ASSERT_NE(filename, nullptr);
    filename->setText(QFileInfo(path).fileName());
    QPointer<QFileDialog> guarded(dialog);
    QTimer::singleShot(200, [guarded, &confirmed]() {
      if (!guarded) {return;}
      auto * warning = qobject_cast<QMessageBox *>(QApplication::activeModalWidget());
      confirmed = warning != nullptr;
      if (warning) {warning->done(QMessageBox::No);}
      QTimer::singleShot(100, guarded.data(), &QDialog::reject);
    });
    QMetaObject::invokeMethod(dialog, "accept", Qt::QueuedConnection);
  });
  proxy.widget->findChild<QAction *>("save")->trigger();
  EXPECT_TRUE(confirmed);
  const QImage saved(path);
  ASSERT_EQ(saved.size(), QSize(1, 1));
  EXPECT_EQ(saved.pixelColor(0, 0), QColor(Qt::green));
}

TEST_F(ImageViewIntegration, ManuallyEnteredCompressedTopicCanAppearLater)
{
  auto * topic = proxy.widget->findChild<QComboBox *>("topic");
  topic->setEditText("/late_custom_name");
  QMetaObject::invokeMethod(topic->lineEdit(), "editingFinished");
  pump(300);
  auto publisher = node->create_publisher<sensor_msgs::msg::CompressedImage>("/late_custom_name", 1);
  pump(1500);
  sensor_msgs::msg::CompressedImage compressed;
  compressed.format = "bgr8; png compressed bgr8";
  cv::Mat bgr(2, 2, CV_8UC3, cv::Scalar(10, 20, 220));
  ASSERT_TRUE(cv::imencode(".png", bgr, compressed.data));
  for (int i = 0; i < 10; ++i) {publisher->publish(compressed); pump(100);}
  EXPECT_EQ(pixel(0), QColor(220, 20, 10));
}

TEST_F(ImageViewIntegration, PerspectiveRestoresTopicAndManualDepthRange)
{
  publish(1000, 2000);
  proxy.widget->findChild<QPushButton *>("mode")->click();
  auto * legend = proxy.widget->findChild<QWidget *>("legend");
  ASSERT_NE(legend, nullptr);
  const QPoint top(25, 24);
  QMouseEvent press(QEvent::MouseButtonPress, top, legend->mapToGlobal(top),
    Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
  QMouseEvent release(QEvent::MouseButtonRelease, top, legend->mapToGlobal(top),
    Qt::LeftButton, Qt::NoButton, Qt::NoModifier);
  QApplication::sendEvent(legend, &press);
  QApplication::sendEvent(legend, &release);
  QApplication::processEvents();
  const double saved_min = legend->property("minimum").toDouble();
  const double saved_max = legend->property("maximum").toDouble();
  TestSettings storage;
  qt_gui_cpp::Settings settings(&storage);
  plugin->saveSettings(settings, settings);
  TestContext other_proxy;
  arc_rqt_plugins::ImageView other;
  other.passInNode(node);
  qt_gui_cpp::PluginContext context(&other_proxy, 2, {});
  other.initPlugin(context);
  other.restoreSettings(settings, settings);
  ASSERT_NE(other_proxy.widget, nullptr);
  EXPECT_EQ(other_proxy.widget->findChild<QComboBox *>("topic")->currentText(), "/image_view_test");
  EXPECT_TRUE(other_proxy.widget->findChild<QPushButton *>("mode")->isChecked());
  EXPECT_FALSE(other_proxy.widget->findChild<QPushButton *>("auto_range")->isChecked());
  auto * other_legend = other_proxy.widget->findChild<QWidget *>("legend");
  ASSERT_NE(other_legend, nullptr);
  EXPECT_DOUBLE_EQ(other_legend->property("minimum").toDouble(), saved_min);
  EXPECT_DOUBLE_EQ(other_legend->property("maximum").toDouble(), saved_max);
  other.shutdownPlugin();
  delete other_proxy.widget;
}

TEST_F(ImageViewIntegration, InvalidDepthAndLegendDoubleClickResetAuto)
{
  publish(0, 0);
  EXPECT_EQ(pixel(0), QColor(0, 0, 0));
  EXPECT_TRUE(proxy.widget->findChild<QLabel *>("status")->text().contains("No valid depth values"));
  publish(1000, 2000);
  auto * legend = proxy.widget->findChild<QWidget *>("legend");
  ASSERT_NE(legend, nullptr);
  const QPoint top(25, 24);
  QMouseEvent press(QEvent::MouseButtonPress, top, legend->mapToGlobal(top),
    Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
  QMouseEvent release(QEvent::MouseButtonRelease, top, legend->mapToGlobal(top),
    Qt::LeftButton, Qt::NoButton, Qt::NoModifier);
  QApplication::sendEvent(legend, &press);
  QApplication::sendEvent(legend, &release);
  QApplication::processEvents();
  EXPECT_FALSE(proxy.widget->findChild<QPushButton *>("auto_range")->isChecked());
  QMouseEvent dbl(QEvent::MouseButtonDblClick, top, legend->mapToGlobal(top),
    Qt::MiddleButton, Qt::MiddleButton, Qt::NoModifier);
  QApplication::sendEvent(legend, &dbl);
  QApplication::processEvents();
  EXPECT_FALSE(proxy.widget->findChild<QPushButton *>("auto_range")->isChecked());
  EXPECT_DOUBLE_EQ(legend->property("minimum").toDouble(), 1.0);
  EXPECT_DOUBLE_EQ(legend->property("maximum").toDouble(), 2.0);
}

TEST_F(ImageViewIntegration, BurstEventuallyShowsLatestFrame)
{
  publish(1000, 2000);
  cv::Mat values = (cv::Mat_<uint16_t>(1, 2) << 1000, 2000);
  auto message = cv_bridge::CvImage(std_msgs::msg::Header(), "16UC1", values).toImageMsg();
  for (int i = 0; i < 500; ++i) {pub->publish(*message);}
  // Repeated final samples avoid relying on best-effort delivery of one packet.
  publish(3000, 1000);
  pump(300);
  EXPECT_EQ(pixel(0), arc_rqt_plugins::depthColor(255));
}

TEST_F(ImageViewIntegration, BenchmarkModeTracksSlidingWindowAndResetsOnTopicChange)
{
  TestContext bench_proxy;
  arc_rqt_plugins::ImageView bench_plugin;
  bench_plugin.passInNode(node);
  qt_gui_cpp::PluginContext context(&bench_proxy, 2, {"--benchmark"});
  bench_plugin.initPlugin(context);
  ASSERT_NE(bench_proxy.widget, nullptr);
  bench_proxy.widget->resize(400, 300);
  bench_proxy.widget->show();

  auto * topics = bench_proxy.widget->findChild<QComboBox *>("topic");
  auto * canvas = bench_proxy.widget->findChild<QGraphicsView *>("canvas");
  ASSERT_NE(topics, nullptr);
  ASSERT_NE(canvas, nullptr);
  topics->setEditText("/image_view_test");
  QMetaObject::invokeMethod(topics->lineEdit(), "editingFinished");
  pump(300);

  cv::Mat values = (cv::Mat_<uint16_t>(1, 2) << 1000, 2000);
  auto message = cv_bridge::CvImage(std_msgs::msg::Header(), "16UC1", values).toImageMsg();
  for (int i = 0; i < 5; ++i) {
    pub->publish(*message);
    pump(70);
    canvas->viewport()->repaint();
    QApplication::processEvents();
  }

  const int count = canvas->property("benchmark_count").toInt();
  const double min_ms = canvas->property("benchmark_min_ms").toDouble();
  const double avg_ms = canvas->property("benchmark_avg_ms").toDouble();
  const double max_ms = canvas->property("benchmark_max_ms").toDouble();
  EXPECT_GE(count, 3);
  EXPECT_LE(count, 100);
  EXPECT_GT(min_ms, 0.0);
  EXPECT_LE(min_ms, avg_ms);
  EXPECT_LE(avg_ms, max_ms);

  // Switching topic resets the 100-frame benchmark accumulator.
  topics->setEditText("/other_topic");
  QMetaObject::invokeMethod(topics->lineEdit(), "editingFinished");
  pump(100);
  EXPECT_EQ(canvas->property("benchmark_count").toInt(), 0);
  EXPECT_DOUBLE_EQ(canvas->property("benchmark_avg_ms").toDouble(), 0.0);

  bench_plugin.shutdownPlugin();
  delete bench_proxy.widget;
}

#include "image_view_integration_test.moc"
