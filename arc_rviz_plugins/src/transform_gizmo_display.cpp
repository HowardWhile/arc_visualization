#include "transform_gizmo_display.h"

#include <algorithm>
#include <cmath>
#include <OgreCamera.h>
#include <OgreViewport.h>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/frame_manager_iface.hpp>
#include <rviz_common/properties/status_property.hpp>
#include <rviz_common/render_panel.hpp>
#include <rviz_common/view_controller.hpp>
#include <rviz_common/view_manager.hpp>
#include <rviz_rendering/render_window.hpp>

namespace arc_rviz_plugins
{

namespace properties = rviz_common::properties;

namespace
{
std::mutex g_registry_mutex;
std::vector<TransformGizmoDisplay *> g_active_displays;

constexpr auto kDragPublishInterval = std::chrono::milliseconds(33);

Vec3 toVec3(const Ogre::Vector3 & v) { return {v.x, v.y, v.z}; }
Ogre::Vector3 toOgre(const Vec3 & v)
{
  return Ogre::Vector3(static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z));
}
Ogre::Quaternion toOgre(const Quat & q)
{
  return Ogre::Quaternion(
    static_cast<float>(q.w), static_cast<float>(q.x),
    static_cast<float>(q.y), static_cast<float>(q.z));
}
Quat toQuat(const Ogre::Quaternion & q) { return {q.x, q.y, q.z, q.w}; }
}  // namespace

TransformGizmoDisplay::TransformGizmoDisplay()
{
  output_topic_prop_ = new properties::RosTopicProperty(
    "Output Topic", "/transform_gizmo/pose", "geometry_msgs/msg/PoseStamped",
    "Topic on which to publish the gizmo pose.", this, SLOT(updateOutputTopic()));

  publish_mode_prop_ = new properties::EnumProperty(
    "Publish Mode", "On Drag",
    "When to publish PoseStamped: continuously while dragging or once on release.",
    this, SLOT(updateConfigProperties()));
  publish_mode_prop_->addOption("On Drag", 0);
  publish_mode_prop_->addOption("On Release", 1);

  publish_tf_prop_ = new properties::BoolProperty(
    "Publish TF", true,
    "Broadcast the gizmo pose as a TF transform on /tf.",
    this, SLOT(updateTfPublisher()));

  tf_child_frame_prop_ = new properties::StringProperty(
    "TF Child Frame", "transform_gizmo",
    "Child frame_id for the broadcast TF transform.",
    publish_tf_prop_, SLOT(updateTfPublisher()), this);

  tf_rate_prop_ = new properties::FloatProperty(
    "TF Rate (Hz)", 30.0f,
    "Periodic TF broadcast rate in Hz (0 broadcasts only on pose changes).",
    publish_tf_prop_, SLOT(updateTfPublisher()), this);
  tf_rate_prop_->setMin(0.0f);
  tf_rate_prop_->setMax(100.0f);

  input_topic_prop_ = new properties::RosTopicProperty(
    "Input Topic", "", "geometry_msgs/msg/PoseStamped",
    "Optional PoseStamped topic to synchronize the gizmo pose (blank disables).",
    this, SLOT(updateInputTopic()));

  reference_frame_prop_ = new properties::TfFrameProperty(
    "Reference Frame", properties::TfFrameProperty::FIXED_FRAME_STRING,
    "TF frame in which the gizmo pose is expressed and published.",
    this, nullptr, true, SLOT(updateConfigProperties()));

  mode_prop_ = new properties::EnumProperty(
    "Mode", "Translate", "Gizmo manipulation mode (shortcut: W = Translate, E = Rotate).",
    this, SLOT(updateConfigProperties()));
  mode_prop_->addOption("Translate", 0);
  mode_prop_->addOption("Rotate", 1);

  space_prop_ = new properties::EnumProperty(
    "Space", "Local", "Gizmo axes orientation space (shortcut: L).",
    this, SLOT(updateConfigProperties()));
  space_prop_->addOption("Local", 0);
  space_prop_->addOption("World", 1);

  scale_prop_ = new properties::FloatProperty(
    "Scale", 1.0f, "Screen-space gizmo size multiplier.",
    this, SLOT(updateConfigProperties()));
  scale_prop_->setMin(0.1f);
  scale_prop_->setMax(10.0f);

  snap_enabled_prop_ = new properties::BoolProperty(
    "Snap Enabled", true, "Snap translation/rotation by default (hold Shift to invert).",
    this, SLOT(updateConfigProperties()));

  translate_snap_prop_ = new properties::FloatProperty(
    "Translate Snap (m)", 0.05f, "Translation snap increment in meters (0 disables).",
    this, SLOT(updateConfigProperties()));
  translate_snap_prop_->setMin(0.0f);

  rotate_snap_prop_ = new properties::FloatProperty(
    "Rotate Snap (deg)", 15.0f, "Rotation snap increment in degrees (0 disables).",
    this, SLOT(updateConfigProperties()));
  rotate_snap_prop_->setMin(0.0f);

  position_prop_ = new properties::VectorProperty(
    "Position", Ogre::Vector3::ZERO, "Gizmo position (x, y, z) in Reference Frame.",
    this, SLOT(updatePositionProperty()));

  rpy_prop_ = new properties::VectorProperty(
    "Orientation RPY (deg)", Ogre::Vector3::ZERO,
    "Gizmo orientation as roll, pitch, yaw in degrees (ZYX convention).",
    this, SLOT(updateRpyProperty()));

  quat_prop_ = new properties::QuaternionProperty(
    "Orientation Quaternion", Ogre::Quaternion::IDENTITY,
    "Gizmo orientation as unit quaternion (x, y, z, w).",
    this, SLOT(updateQuaternionProperty()));
}

TransformGizmoDisplay::~TransformGizmoDisplay()
{
  unregisterDisplay(this);
  subscriber_.reset();
  tf_publisher_.reset();
  publisher_.reset();
  visual_.reset();
}

void TransformGizmoDisplay::registerDisplay(TransformGizmoDisplay * display)
{
  std::lock_guard<std::mutex> lock(g_registry_mutex);
  if (std::find(g_active_displays.begin(), g_active_displays.end(), display) ==
    g_active_displays.end())
  {
    g_active_displays.push_back(display);
  }
}

void TransformGizmoDisplay::unregisterDisplay(TransformGizmoDisplay * display)
{
  std::lock_guard<std::mutex> lock(g_registry_mutex);
  g_active_displays.erase(
    std::remove(g_active_displays.begin(), g_active_displays.end(), display),
    g_active_displays.end());
}

std::vector<TransformGizmoDisplay *> TransformGizmoDisplay::activeDisplays()
{
  std::lock_guard<std::mutex> lock(g_registry_mutex);
  return g_active_displays;
}

void TransformGizmoDisplay::onInitialize()
{
  const auto node = context_->getRosNodeAbstraction();
  output_topic_prop_->initialize(node);
  input_topic_prop_->initialize(node);
  reference_frame_prop_->setFrameManager(context_->getFrameManager());

  visual_ = std::make_unique<TransformGizmoVisual>(scene_manager_, scene_node_);
  visual_->setVisible(false);

  updateConfigProperties();
  syncPropertiesFromCore();
}

void TransformGizmoDisplay::onEnable()
{
  registerDisplay(this);
  updateOutputTopic();
  updateTfPublisher();
  updateInputTopic();
  if (visual_) {
    visual_->setVisible(true);
  }
  syncVisual();
}

void TransformGizmoDisplay::onDisable()
{
  unregisterDisplay(this);
  if (core_.isDragging()) {
    core_.cancelDrag();
  }
  highlighted_handle_ = GizmoHandle::None;
  subscriber_.reset();
  tf_publisher_.reset();
  publisher_.reset();
  if (visual_) {
    visual_->setVisible(false);
  }
}

void TransformGizmoDisplay::fixedFrameChanged()
{
  syncVisual();
}

std::string TransformGizmoDisplay::resolvedReferenceFrame() const
{
  const std::string frame = reference_frame_prop_->getFrameStd();
  if (frame.empty() || frame == properties::TfFrameProperty::FIXED_FRAME_STRING.toStdString()) {
    return fixed_frame_.toStdString();
  }
  return frame;
}

bool TransformGizmoDisplay::getReferenceToFixedTransform(
  Ogre::Vector3 & pos, Ogre::Quaternion & ori) const
{
  if (!context_ || !context_->getFrameManager()) {
    return false;
  }
  const std::string ref = resolvedReferenceFrame();
  if (ref.empty() || ref == fixed_frame_.toStdString()) {
    pos = Ogre::Vector3::ZERO;
    ori = Ogre::Quaternion::IDENTITY;
    return true;
  }
  return context_->getFrameManager()->getTransform(ref, rclcpp::Time(0), pos, ori);
}

Ray TransformGizmoDisplay::fixedRayToReference(
  const Ray & ray_fixed, const Ogre::Vector3 & ref_pos, const Ogre::Quaternion & ref_ori) const
{
  const Ogre::Quaternion inv_ori = ref_ori.Inverse();
  const Ogre::Vector3 o = inv_ori * (toOgre(ray_fixed.origin) - ref_pos);
  const Ogre::Vector3 d = (inv_ori * toOgre(ray_fixed.direction)).normalisedCopy();
  return {toVec3(o), toVec3(d)};
}

CameraState TransformGizmoDisplay::fixedCameraToReference(
  const CameraState & cam_fixed,
  const Ogre::Vector3 & ref_pos,
  const Ogre::Quaternion & ref_ori) const
{
  const Ogre::Quaternion inv_ori = ref_ori.Inverse();
  CameraState cam_ref = cam_fixed;
  cam_ref.position = toVec3(inv_ori * (toOgre(cam_fixed.position) - ref_pos));
  cam_ref.forward = toVec3((inv_ori * toOgre(cam_fixed.forward)).normalisedCopy());
  cam_ref.right = toVec3((inv_ori * toOgre(cam_fixed.right)).normalisedCopy());
  cam_ref.up = toVec3((inv_ori * toOgre(cam_fixed.up)).normalisedCopy());
  return cam_ref;
}

HitResult TransformGizmoDisplay::hitTestFixedFrame(
  const Ray & ray_fixed, const CameraState & cam_fixed) const
{
  if (!isEnabled()) { return {}; }
  Ogre::Vector3 ref_pos;
  Ogre::Quaternion ref_ori;
  if (!getReferenceToFixedTransform(ref_pos, ref_ori)) {
    return {};
  }
  return core_.hitTest(
    fixedRayToReference(ray_fixed, ref_pos, ref_ori),
    fixedCameraToReference(cam_fixed, ref_pos, ref_ori));
}

bool TransformGizmoDisplay::beginDragFixedFrame(
  GizmoHandle handle, const Ray & ray_fixed, const CameraState & cam_fixed)
{
  if (!isEnabled()) { return false; }
  Ogre::Vector3 ref_pos;
  Ogre::Quaternion ref_ori;
  if (!getReferenceToFixedTransform(ref_pos, ref_ori)) {
    return false;
  }
  published_during_drag_ = false;
  last_drag_publish_ = std::chrono::steady_clock::time_point{};
  const bool started = core_.beginDrag(
    handle,
    fixedRayToReference(ray_fixed, ref_pos, ref_ori),
    fixedCameraToReference(cam_fixed, ref_pos, ref_ori));
  if (started) {
    highlighted_handle_ = handle;
    syncVisual();
  }
  return started;
}

bool TransformGizmoDisplay::updateDragFixedFrame(const Ray & ray_fixed, bool shift_held)
{
  if (!core_.isDragging()) { return false; }
  Ogre::Vector3 ref_pos;
  Ogre::Quaternion ref_ori;
  if (!getReferenceToFixedTransform(ref_pos, ref_ori)) {
    return false;
  }
  const bool changed = core_.updateDrag(
    fixedRayToReference(ray_fixed, ref_pos, ref_ori), shift_held);
  if (changed) {
    syncPropertiesFromCore();
    syncVisual();
    maybePublishDuringDrag();
  }
  return changed;
}

void TransformGizmoDisplay::endDrag()
{
  if (!core_.isDragging()) { return; }
  core_.endDrag();
  syncPropertiesFromCore();
  syncVisual();
  publishPose();
  published_during_drag_ = false;
}

void TransformGizmoDisplay::cancelDrag()
{
  if (!core_.isDragging()) { return; }
  core_.cancelDrag();
  syncPropertiesFromCore();
  syncVisual();
  if (published_during_drag_) {
    publishPose();
  }
  published_during_drag_ = false;
}

void TransformGizmoDisplay::setHighlightedHandle(GizmoHandle handle)
{
  if (highlighted_handle_ == handle) { return; }
  highlighted_handle_ = handle;
  syncVisual();
}

void TransformGizmoDisplay::setMode(GizmoMode mode)
{
  mode_prop_->setValue(mode == GizmoMode::Translate ? "Translate" : "Rotate");
}

void TransformGizmoDisplay::toggleSpace()
{
  space_prop_->setValue(core_.config().space == GizmoSpace::Local ? "World" : "Local");
}

void TransformGizmoDisplay::updateOutputTopic()
{
  publisher_.reset();
  if (!isEnabled() || !context_) { return; }
  const std::string topic = output_topic_prop_->getTopicStd();
  if (topic.empty()) { return; }
  auto node = context_->getRosNodeAbstraction().lock();
  if (!node) { return; }
  publisher_ = node->get_raw_node()->create_publisher<geometry_msgs::msg::PoseStamped>(
    topic, rclcpp::QoS(10));
}

void TransformGizmoDisplay::updateTfPublisher()
{
  const bool enabled = publish_tf_prop_->getBool();
  tf_child_frame_prop_->setHidden(!enabled);
  tf_rate_prop_->setHidden(!enabled);
  tf_publisher_.reset();
  deleteStatus("TF");
  if (!enabled || !isEnabled() || !context_) { return; }
  auto node = context_->getRosNodeAbstraction().lock();
  if (!node) { return; }
  tf_publisher_ = node->get_raw_node()->create_publisher<tf2_msgs::msg::TFMessage>(
    "/tf", rclcpp::QoS(100));
  last_tf_publish_ = std::chrono::steady_clock::time_point{};
  publishTf();
}

void TransformGizmoDisplay::updateInputTopic()
{
  subscriber_.reset();
  {
    std::lock_guard<std::mutex> lock(input_mutex_);
    pending_input_pose_.reset();
  }
  if (!isEnabled() || !context_) { return; }
  const std::string topic = input_topic_prop_->getTopicStd();
  if (topic.empty()) { return; }
  auto node = context_->getRosNodeAbstraction().lock();
  if (!node) { return; }
  subscriber_ = node->get_raw_node()->create_subscription<geometry_msgs::msg::PoseStamped>(
    topic, rclcpp::QoS(10),
    [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
      if (!msg) { return; }
      std::lock_guard<std::mutex> lock(input_mutex_);
      pending_input_pose_ = *msg;
    });
}

void TransformGizmoDisplay::updateConfigProperties()
{
  GizmoConfig cfg;
  cfg.mode = (mode_prop_->getOptionInt() == 1) ? GizmoMode::Rotate : GizmoMode::Translate;
  cfg.space = (space_prop_->getOptionInt() == 1) ? GizmoSpace::World : GizmoSpace::Local;
  cfg.scale_multiplier = static_cast<double>(scale_prop_->getFloat());
  cfg.snap_enabled = snap_enabled_prop_->getBool();
  cfg.translate_snap_m = static_cast<double>(translate_snap_prop_->getFloat());
  cfg.rotate_snap_deg = static_cast<double>(rotate_snap_prop_->getFloat());
  core_.setConfig(cfg);
  syncVisual();
}

void TransformGizmoDisplay::updatePositionProperty()
{
  if (updating_properties_) { return; }
  const Ogre::Vector3 p = position_prop_->getVector();
  Pose pose = core_.pose();
  pose.position = {p.x, p.y, p.z};
  core_.setPose(pose);
  syncVisual();
  publishPose();
}

void TransformGizmoDisplay::updateRpyProperty()
{
  if (updating_properties_) { return; }
  const Ogre::Vector3 rpy = rpy_prop_->getVector();
  Pose pose = core_.pose();
  pose.orientation = TransformGizmoCore::rpyDegToQuat({rpy.x, rpy.y, rpy.z});
  core_.setPose(pose);
  syncPropertiesFromCore();
  syncVisual();
  publishPose();
}

void TransformGizmoDisplay::updateQuaternionProperty()
{
  if (updating_properties_) { return; }
  const Ogre::Quaternion q_in = quat_prop_->getQuaternion();
  const auto unit = TransformGizmoCore::normalizeQuat({q_in.x, q_in.y, q_in.z, q_in.w});
  if (unit) {
    Pose pose = core_.pose();
    pose.orientation = *unit;
    core_.setPose(pose);
    syncPropertiesFromCore();
    syncVisual();
    publishPose();
  } else {
    // Restore previous valid unit quaternion
    syncPropertiesFromCore();
  }
}

void TransformGizmoDisplay::syncPropertiesFromCore()
{
  updating_properties_ = true;
  const Pose & pose = core_.pose();
  position_prop_->setVector(toOgre(pose.position));
  const RpyDeg rpy = TransformGizmoCore::quatToRpyDeg(pose.orientation);
  rpy_prop_->setVector(Ogre::Vector3(
    static_cast<float>(rpy.roll),
    static_cast<float>(rpy.pitch),
    static_cast<float>(rpy.yaw)));
  quat_prop_->setQuaternion(toOgre(pose.orientation));
  updating_properties_ = false;
}

void TransformGizmoDisplay::publishPose()
{
  if (!context_) { return; }
  auto node = context_->getRosNodeAbstraction().lock();
  if (!node) { return; }

  if (publisher_) {
    geometry_msgs::msg::PoseStamped msg;
    msg.header.stamp = node->get_raw_node()->now();
    msg.header.frame_id = resolvedReferenceFrame();
    const Pose & pose = core_.pose();
    msg.pose.position.x = pose.position.x;
    msg.pose.position.y = pose.position.y;
    msg.pose.position.z = pose.position.z;
    msg.pose.orientation.x = pose.orientation.x;
    msg.pose.orientation.y = pose.orientation.y;
    msg.pose.orientation.z = pose.orientation.z;
    msg.pose.orientation.w = pose.orientation.w;
    publisher_->publish(msg);
  }
  publishTf();
}

void TransformGizmoDisplay::publishTf()
{
  if (!tf_publisher_ || !publish_tf_prop_->getBool() || !context_) { return; }
  const std::string parent_frame = resolvedReferenceFrame();
  const std::string child_frame = tf_child_frame_prop_->getStdString();
  if (parent_frame.empty() || child_frame.empty() || child_frame == parent_frame) {
    setStatus(
      properties::StatusProperty::Warn, "TF",
      "TF Child Frame must be non-empty and different from Reference Frame.");
    return;
  }
  deleteStatus("TF");
  auto node = context_->getRosNodeAbstraction().lock();
  if (!node) { return; }

  tf2_msgs::msg::TFMessage tf_msg;
  geometry_msgs::msg::TransformStamped ts;
  ts.header.stamp = node->get_raw_node()->now();
  ts.header.frame_id = parent_frame;
  ts.child_frame_id = child_frame;
  const Pose & pose = core_.pose();
  ts.transform.translation.x = pose.position.x;
  ts.transform.translation.y = pose.position.y;
  ts.transform.translation.z = pose.position.z;
  ts.transform.rotation.x = pose.orientation.x;
  ts.transform.rotation.y = pose.orientation.y;
  ts.transform.rotation.z = pose.orientation.z;
  ts.transform.rotation.w = pose.orientation.w;
  tf_msg.transforms.push_back(ts);
  tf_publisher_->publish(tf_msg);
  last_tf_publish_ = std::chrono::steady_clock::now();
}

void TransformGizmoDisplay::maybePublishPeriodicTf()
{
  if (!tf_publisher_ || !publish_tf_prop_->getBool()) { return; }
  const float rate_hz = tf_rate_prop_->getFloat();
  if (rate_hz <= 0.0f) { return; }
  const auto now = std::chrono::steady_clock::now();
  const auto interval = std::chrono::duration<double>(1.0 / static_cast<double>(rate_hz));
  if (last_tf_publish_.time_since_epoch().count() == 0 || (now - last_tf_publish_) >= interval) {
    publishTf();
  }
}

void TransformGizmoDisplay::maybePublishDuringDrag()
{
  if (publish_mode_prop_->getOptionInt() != 0) {
    return;  // On Release mode
  }
  const auto now = std::chrono::steady_clock::now();
  if (last_drag_publish_.time_since_epoch().count() == 0 ||
    (now - last_drag_publish_) >= kDragPublishInterval)
  {
    publishPose();
    last_drag_publish_ = now;
    published_during_drag_ = true;
  }
}

void TransformGizmoDisplay::processPendingInputPose()
{
  std::optional<geometry_msgs::msg::PoseStamped> incoming;
  {
    std::lock_guard<std::mutex> lock(input_mutex_);
    if (!pending_input_pose_) { return; }
    incoming = std::move(pending_input_pose_);
    pending_input_pose_.reset();
  }
  if (core_.isDragging()) {
    return;
  }

  Pose new_pose;
  new_pose.position = {
    incoming->pose.position.x, incoming->pose.position.y, incoming->pose.position.z};
  new_pose.orientation = TransformGizmoCore::normalizeQuat({
    incoming->pose.orientation.x, incoming->pose.orientation.y,
    incoming->pose.orientation.z, incoming->pose.orientation.w}).value_or(Quat{});

  const std::string src_frame = incoming->header.frame_id;
  const std::string ref_frame = resolvedReferenceFrame();
  if (!src_frame.empty() && !ref_frame.empty() && src_frame != ref_frame) {
    Ogre::Vector3 src_pos, ref_pos;
    Ogre::Quaternion src_ori, ref_ori;
    auto * fm = context_->getFrameManager();
    const rclcpp::Time stamp(incoming->header.stamp);
    const bool ok_src = fm->getTransform(src_frame, stamp, src_pos, src_ori) ||
      fm->getTransform(src_frame, rclcpp::Time(0), src_pos, src_ori);
    const bool ok_ref = getReferenceToFixedTransform(ref_pos, ref_ori);
    if (!ok_src || !ok_ref) {
      setStatus(
        properties::StatusProperty::Warn, "Input Topic",
        QString("Cannot transform input pose from '%1' to '%2'")
          .arg(QString::fromStdString(src_frame), QString::fromStdString(ref_frame)));
      return;
    }
    deleteStatus("Input Topic");
    const Ogre::Vector3 pos_fixed = src_pos + src_ori * toOgre(new_pose.position);
    const Ogre::Quaternion ori_fixed = src_ori * toOgre(new_pose.orientation);
    const Ogre::Quaternion inv_ref = ref_ori.Inverse();
    new_pose.position = toVec3(inv_ref * (pos_fixed - ref_pos));
    new_pose.orientation = toQuat(inv_ref * ori_fixed);
  } else {
    deleteStatus("Input Topic");
  }

  core_.setPose(new_pose);
  syncPropertiesFromCore();
  syncVisual();
}

void TransformGizmoDisplay::syncVisual()
{
  if (!visual_ || !context_) { return; }
  if (!isEnabled()) {
    visual_->setVisible(false);
    return;
  }

  Ogre::Vector3 ref_pos;
  Ogre::Quaternion ref_ori;
  if (!getReferenceToFixedTransform(ref_pos, ref_ori)) {
    setStatus(
      properties::StatusProperty::Warn, "Reference Frame",
      QString("No TF transform for frame '%1'").arg(QString::fromStdString(resolvedReferenceFrame())));
    visual_->setVisible(false);
    return;
  }
  deleteStatus("Reference Frame");
  visual_->setVisible(true);

  const Pose & pose_ref = core_.pose();
  const Ogre::Vector3 pos_fixed = ref_pos + ref_ori * toOgre(pose_ref.position);
  const Ogre::Quaternion gizmo_ori_fixed = (core_.config().space == GizmoSpace::Local)
    ? (ref_ori * toOgre(pose_ref.orientation))
    : ref_ori;

  // Query active RViz2 camera for screen-space scaling & camera-facing center square
  CameraState cam_fixed;
  Ogre::Vector3 cam_right = Ogre::Vector3::UNIT_X;
  Ogre::Vector3 cam_up = Ogre::Vector3::UNIT_Y;
  if (auto * vm = context_->getViewManager()) {
    if (auto * vc = vm->getCurrent()) {
      if (auto * cam = vc->getCamera()) {
        cam_fixed.position = toVec3(cam->getDerivedPosition());
        cam_fixed.forward = toVec3(cam->getDerivedDirection());
        cam_right = cam->getDerivedRight().normalisedCopy();
        cam_up = cam->getDerivedUp().normalisedCopy();
        cam_fixed.right = toVec3(cam_right);
        cam_fixed.up = toVec3(cam_up);
        cam_fixed.orthographic = (cam->getProjectionType() == Ogre::PT_ORTHOGRAPHIC);
        cam_fixed.fov_y_rad = cam->getFOVy().valueRadians();
        cam_fixed.ortho_height = cam->getOrthoWindowHeight();
        if (auto * vp = cam->getViewport()) {
          cam_fixed.viewport_height_px = static_cast<double>(std::max(1, vp->getActualHeight()));
        }
      }
    }
  }

  const double world_scale = TransformGizmoCore::computeWorldScale(
    toVec3(pos_fixed), cam_fixed, core_.config().scale_multiplier);

  DragFeedback fb_fixed = core_.feedback();
  fb_fixed.rotation_axis = toVec3((ref_ori * toOgre(fb_fixed.rotation_axis)).normalisedCopy());
  fb_fixed.rotation_start_dir =
    toVec3((ref_ori * toOgre(fb_fixed.rotation_start_dir)).normalisedCopy());

  visual_->update(
    pos_fixed, gizmo_ori_fixed, world_scale,
    core_.config().mode, highlighted_handle_, fb_fixed, cam_right, cam_up);
  context_->queueRender();
}

void TransformGizmoDisplay::update(float /*wall_dt*/, float /*ros_dt*/)
{
  processPendingInputPose();
  maybePublishPeriodicTf();
  syncVisual();
}

}  // namespace arc_rviz_plugins

PLUGINLIB_EXPORT_CLASS(arc_rviz_plugins::TransformGizmoDisplay, rviz_common::Display)
