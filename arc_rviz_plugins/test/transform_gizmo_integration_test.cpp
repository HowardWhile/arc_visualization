#include <chrono>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <memory>
#include <mutex>
#include <vector>

#include <gtest/gtest.h>
#include <QApplication>
#include <QKeyEvent>
#include <QThread>
#include <QVBoxLayout>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <rviz_common/display.hpp>
#include <rviz_common/properties/quaternion_property.hpp>
#include <rviz_common/properties/vector_property.hpp>
#include <rviz_common/render_panel.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction.hpp>
#include <rviz_common/tool.hpp>
#include <rviz_common/tool_manager.hpp>
#include <rviz_common/visualization_manager.hpp>
#include <rviz_rendering/render_window.hpp>

#include "transform_gizmo_display.h"

namespace
{
bool waitUntil(const std::function<bool()> & predicate, int timeout_ms = 5000)
{
  const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  while (std::chrono::steady_clock::now() < end) {
    QCoreApplication::processEvents();
    if (predicate()) { return true; }
    QThread::msleep(10);
  }
  return false;
}
}  // namespace

TEST(TransformGizmoIntegration, LoadsPluginsSyncsPropertiesAndPublishesSubscribesPoseStamped)
{
  if (!std::getenv("DISPLAY")) {
    GTEST_SKIP() << "Requires X server/OpenGL; run with DISPLAY set.";
  }

  int argc = 1;
  char name[] = "transform_gizmo_integration";
  char * argv[] = {name, nullptr};
  QApplication app(argc, argv);
  rclcpp::init(argc, argv);

  auto abstraction =
    std::make_shared<rviz_common::ros_integration::RosNodeAbstraction>("transform_gizmo_test");
  auto node = abstraction->get_raw_node();
  auto peer = std::make_shared<rclcpp::Node>("transform_gizmo_peer");

  QWidget window;
  QVBoxLayout layout(&window);
  rviz_common::RenderPanel panel;
  layout.addWidget(&panel);
  window.resize(640, 480);
  window.show();
  QCoreApplication::processEvents();
  panel.getRenderWindow()->initialize();

  rviz_common::VisualizationManager manager(&panel, abstraction, nullptr, node->get_clock());
  panel.initialize(&manager);
  manager.initialize();
  manager.setFixedFrame("map");
  manager.startUpdate();

  // 1. Load Display and Tool via pluginlib
  auto * display = manager.createDisplay("arc_rviz_plugins/TransformGizmo", "TransformGizmo", true);
  ASSERT_NE(display, nullptr);
  ASSERT_EQ(display->getClassId(), "arc_rviz_plugins/TransformGizmo");

  auto * tool = manager.getToolManager()->addTool("arc_rviz_plugins/TransformGizmoTool");
  ASSERT_NE(tool, nullptr);
  EXPECT_EQ(tool->getShortcutKey(), 'g');

  // 2. Verify default properties
  EXPECT_EQ(display->subProp("Publish Mode")->getValue().toString(), "On Drag");
  EXPECT_TRUE(display->subProp("Publish TF")->getValue().toBool());
  EXPECT_EQ(
    display->subProp("Publish TF")->subProp("TF Child Frame")->getValue().toString(),
    "transform_gizmo");
  EXPECT_EQ(display->subProp("Mode")->getValue().toString(), "Translate");
  EXPECT_EQ(display->subProp("Space")->getValue().toString(), "Local");
  EXPECT_FLOAT_EQ(display->subProp("Scale")->getValue().toFloat(), 1.0f);
  EXPECT_TRUE(display->subProp("Snap Enabled")->getValue().toBool());
  EXPECT_FLOAT_EQ(display->subProp("Translate Snap (m)")->getValue().toFloat(), 0.05f);
  EXPECT_FLOAT_EQ(display->subProp("Rotate Snap (deg)")->getValue().toFloat(), 15.0f);

  // 3. Configure unique output/input topics and subscribe from peer node
  const std::string out_topic = "/test_transform_gizmo/out_pose";
  const std::string in_topic = "/test_transform_gizmo/in_pose";
  display->subProp("Output Topic")->setValue(QString::fromStdString(out_topic));
  display->subProp("Input Topic")->setValue(QString::fromStdString(in_topic));

  std::mutex rx_mutex;
  std::vector<geometry_msgs::msg::PoseStamped> received;
  auto sub = peer->create_subscription<geometry_msgs::msg::PoseStamped>(
    out_topic, rclcpp::QoS(10),
    [&](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(rx_mutex);
      received.push_back(*msg);
    });
  auto pub = peer->create_publisher<geometry_msgs::msg::PoseStamped>(in_topic, rclcpp::QoS(10));

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(peer);
  auto spinPeer = [&]() { exec.spin_some(); };

  // Wait for discovery
  ASSERT_TRUE(waitUntil([&]() {
    spinPeer();
    return sub->get_publisher_count() >= 1 && pub->get_subscription_count() >= 1;
  }));

  // 4. Bidirectional RPY <-> Quaternion sync & immediate publish on property edit
  auto * rpy_prop = dynamic_cast<rviz_common::properties::VectorProperty *>(
    display->subProp("Orientation RPY (deg)"));
  auto * quat_prop = dynamic_cast<rviz_common::properties::QuaternionProperty *>(
    display->subProp("Orientation Quaternion"));
  auto * pos_prop = dynamic_cast<rviz_common::properties::VectorProperty *>(
    display->subProp("Position"));
  ASSERT_NE(rpy_prop, nullptr);
  ASSERT_NE(quat_prop, nullptr);
  ASSERT_NE(pos_prop, nullptr);

  rpy_prop->setVector(Ogre::Vector3(0.0f, 0.0f, 90.0f));
  const Ogre::Quaternion q_after_rpy = quat_prop->getQuaternion();
  EXPECT_NEAR(q_after_rpy.z, std::sqrt(0.5), 1e-3);
  EXPECT_NEAR(q_after_rpy.w, std::sqrt(0.5), 1e-3);

  ASSERT_TRUE(waitUntil([&]() {
    spinPeer();
    std::lock_guard<std::mutex> lock(rx_mutex);
    return !received.empty();
  }));
  {
    std::lock_guard<std::mutex> lock(rx_mutex);
    EXPECT_EQ(received.back().header.frame_id, "map");
    EXPECT_NEAR(received.back().pose.orientation.z, std::sqrt(0.5), 1e-3);
    received.clear();
  }

  // Zero quaternion should be rejected and restore previous valid quaternion
  quat_prop->setQuaternion(Ogre::Quaternion(0.0f, 0.0f, 0.0f, 0.0f));
  EXPECT_NEAR(quat_prop->getQuaternion().z, std::sqrt(0.5), 1e-3);

  // Valid non-unit quaternion -> normalizes and syncs RPY (180 deg yaw)
  quat_prop->setQuaternion(Ogre::Quaternion(0.0f, 0.0f, 0.0f, 2.0f));
  EXPECT_NEAR(quat_prop->getQuaternion().z, 1.0, 1e-3);
  EXPECT_NEAR(std::abs(rpy_prop->getVector().z), 180.0f, 1e-1f);
  ASSERT_TRUE(waitUntil([&]() {
    spinPeer();
    std::lock_guard<std::mutex> lock(rx_mutex);
    return !received.empty();
  }));
  {
    std::lock_guard<std::mutex> lock(rx_mutex);
    received.clear();
  }

  // 5. Input Topic updates gizmo pose without echoing back to Output Topic
  geometry_msgs::msg::PoseStamped incoming;
  incoming.header.frame_id = "map";
  incoming.pose.position.x = 1.25;
  incoming.pose.position.y = -0.5;
  incoming.pose.position.z = 0.75;
  incoming.pose.orientation.w = 1.0;
  pub->publish(incoming);

  ASSERT_TRUE(waitUntil([&]() {
    spinPeer();
    return std::abs(pos_prop->getVector().x - 1.25f) < 1e-3f;
  }));
  EXPECT_NEAR(pos_prop->getVector().y, -0.5f, 1e-3f);
  EXPECT_NEAR(pos_prop->getVector().z, 0.75f, 1e-3f);

  // Ensure no echo was published back to Output Topic
  for (int i = 0; i < 10; ++i) {
    QCoreApplication::processEvents();
    spinPeer();
    QThread::msleep(10);
  }
  {
    std::lock_guard<std::mutex> lock(rx_mutex);
    EXPECT_TRUE(received.empty());
  }

  // 5b. Cross-frame Input Topic TF transform (base_link -> map offset by +2.0 in X)
  auto tf_pub = peer->create_publisher<tf2_msgs::msg::TFMessage>(
    "/tf_static", rclcpp::QoS(1).transient_local().reliable());
  tf2_msgs::msg::TFMessage tf_msg;
  geometry_msgs::msg::TransformStamped ts;
  ts.header.frame_id = "map";
  ts.child_frame_id = "base_link";
  ts.transform.translation.x = 2.0;
  ts.transform.rotation.w = 1.0;
  tf_msg.transforms.push_back(ts);
  tf_pub->publish(tf_msg);
  QThread::msleep(50);
  QCoreApplication::processEvents();

  geometry_msgs::msg::PoseStamped in_base;
  in_base.header.frame_id = "base_link";
  in_base.pose.position.x = 0.5;
  in_base.pose.orientation.w = 1.0;
  pub->publish(in_base);
  ASSERT_TRUE(waitUntil([&]() {
    spinPeer();
    return std::abs(pos_prop->getVector().x - 2.5f) < 1e-3f;
  }));

  // 6. Drag publishing (On Drag & On Release) + ignore Input Topic while dragging + Esc cancel
  auto * gizmo_display = dynamic_cast<arc_rviz_plugins::TransformGizmoDisplay *>(display);
  ASSERT_NE(gizmo_display, nullptr);
  arc_rviz_plugins::CameraState cam;
  cam.position = {2.5, 0.0, 5.0};
  cam.forward = {0.0, 0.0, -1.0};
  cam.right = {1.0, 0.0, 0.0};
  cam.up = {0.0, 1.0, 0.0};
  auto makeRay = [&](double tx) {
    arc_rviz_plugins::Vec3 d = arc_rviz_plugins::Vec3{tx, 0.0, 0.0} - cam.position;
    return arc_rviz_plugins::Ray{cam.position, d.normalized()};
  };

  // On Drag publishes mid-drag and ignores Input Topic during drag
  ASSERT_TRUE(gizmo_display->beginDragFixedFrame(
    arc_rviz_plugins::GizmoHandle::TranslatePosX, makeRay(2.6), cam));
  gizmo_display->updateDragFixedFrame(makeRay(3.1), /*shift_held=*/true);
  ASSERT_TRUE(waitUntil([&]() {
    spinPeer();
    std::lock_guard<std::mutex> lock(rx_mutex);
    return !received.empty();
  }));
  // Incoming pose during active drag must be ignored
  incoming.pose.position.x = 9.0;
  pub->publish(incoming);
  for (int i = 0; i < 6; ++i) {
    QCoreApplication::processEvents();
    spinPeer();
    QThread::msleep(10);
  }
  EXPECT_NEAR(pos_prop->getVector().x, 3.0f, 1e-2f);
  gizmo_display->endDrag();

  // Drain the final pose published by endDrag() before testing On Release
  for (int i = 0; i < 6; ++i) {
    QCoreApplication::processEvents();
    spinPeer();
    QThread::msleep(10);
  }
  {
    std::lock_guard<std::mutex> lock(rx_mutex);
    received.clear();
  }
  display->subProp("Publish Mode")->setValue("On Release");
  ASSERT_TRUE(gizmo_display->beginDragFixedFrame(
    arc_rviz_plugins::GizmoHandle::TranslatePosX, makeRay(3.1), cam));
  gizmo_display->updateDragFixedFrame(makeRay(3.6), /*shift_held=*/true);
  for (int i = 0; i < 6; ++i) {
    QCoreApplication::processEvents();
    spinPeer();
    QThread::msleep(10);
  }
  {
    std::lock_guard<std::mutex> lock(rx_mutex);
    EXPECT_TRUE(received.empty());
  }
  gizmo_display->endDrag();
  ASSERT_TRUE(waitUntil([&]() {
    spinPeer();
    std::lock_guard<std::mutex> lock(rx_mutex);
    return !received.empty();
  }));
  {
    std::lock_guard<std::mutex> lock(rx_mutex);
    EXPECT_NEAR(received.back().pose.position.x, 3.5, 1e-2);
  }

  // 7. Verify TF broadcast on /tf matches current pose and frame
  std::mutex tf_rx_mutex;
  std::optional<geometry_msgs::msg::TransformStamped> received_tf;
  auto tf_sub = peer->create_subscription<tf2_msgs::msg::TFMessage>(
    "/tf", rclcpp::QoS(100),
    [&](const tf2_msgs::msg::TFMessage::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(tf_rx_mutex);
      for (const auto & t : msg->transforms) {
        if (t.child_frame_id == "transform_gizmo") {
          received_tf = t;
        }
      }
    });
  ASSERT_TRUE(waitUntil([&]() {
    spinPeer();
    std::lock_guard<std::mutex> lock(tf_rx_mutex);
    return received_tf.has_value();
  }));
  {
    std::lock_guard<std::mutex> lock(tf_rx_mutex);
    EXPECT_EQ(received_tf->header.frame_id, "map");
    EXPECT_EQ(received_tf->child_frame_id, "transform_gizmo");
    EXPECT_NEAR(received_tf->transform.translation.x, 3.5, 1e-2);
  }

  // Disabling Publish TF hides child properties
  auto * pub_tf_prop = display->subProp("Publish TF");
  pub_tf_prop->setValue(false);
  EXPECT_TRUE(pub_tf_prop->subProp("TF Child Frame")->getHidden());

  // 8. Tool keyboard shortcuts: E (Rotate), W (Translate), L (Local <-> World)
  QKeyEvent key_e(QEvent::KeyPress, Qt::Key_E, Qt::NoModifier);
  tool->processKeyEvent(&key_e, &panel);
  EXPECT_EQ(display->subProp("Mode")->getValue().toString(), "Rotate");

  QKeyEvent key_w(QEvent::KeyPress, Qt::Key_W, Qt::NoModifier);
  tool->processKeyEvent(&key_w, &panel);
  EXPECT_EQ(display->subProp("Mode")->getValue().toString(), "Translate");

  QKeyEvent key_l(QEvent::KeyPress, Qt::Key_L, Qt::NoModifier);
  tool->processKeyEvent(&key_l, &panel);
  EXPECT_EQ(display->subProp("Space")->getValue().toString(), "World");

  manager.stopUpdate();
  rclcpp::shutdown();
}
