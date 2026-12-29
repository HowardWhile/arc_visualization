#pragma once

#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <OgreQuaternion.h>
#include <OgreVector.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/display.hpp>
#include <rviz_common/properties/bool_property.hpp>
#include <rviz_common/properties/enum_property.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <rviz_common/properties/quaternion_property.hpp>
#include <rviz_common/properties/ros_topic_property.hpp>
#include <rviz_common/properties/string_property.hpp>
#include <rviz_common/properties/tf_frame_property.hpp>
#include <rviz_common/properties/vector_property.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "transform_gizmo_core.h"
#include "transform_gizmo_visual.h"

namespace arc_rviz_plugins
{

class TransformGizmoDisplay : public rviz_common::Display
{
  Q_OBJECT

public:
  TransformGizmoDisplay();
  ~TransformGizmoDisplay() override;

  // In-process registry of enabled Gizmo displays for TransformGizmoTool
  static std::vector<TransformGizmoDisplay *> activeDisplays();

  // Tool interaction interface (rays and camera are in Fixed Frame)
  HitResult hitTestFixedFrame(const Ray & ray_fixed, const CameraState & cam_fixed) const;
  bool beginDragFixedFrame(
    GizmoHandle handle, const Ray & ray_fixed, const CameraState & cam_fixed);
  bool updateDragFixedFrame(const Ray & ray_fixed, bool shift_held);
  void endDrag();
  void cancelDrag();
  void setHighlightedHandle(GizmoHandle handle);

  void setMode(GizmoMode mode);
  void toggleSpace();
  GizmoMode mode() const { return core_.config().mode; }
  GizmoSpace space() const { return core_.config().space; }
  bool isDragging() const { return core_.isDragging(); }
  const DragFeedback & dragFeedback() const { return core_.feedback(); }
  std::string resolvedReferenceFrame() const;

protected:
  void onInitialize() override;
  void onEnable() override;
  void onDisable() override;
  void update(float wall_dt, float ros_dt) override;
  void fixedFrameChanged() override;

private Q_SLOTS:
  void updateOutputTopic();
  void updateTfPublisher();
  void updateInputTopic();
  void updateConfigProperties();
  void updatePositionProperty();
  void updateRpyProperty();
  void updateQuaternionProperty();

private:
  static void registerDisplay(TransformGizmoDisplay * display);
  static void unregisterDisplay(TransformGizmoDisplay * display);

  bool getReferenceToFixedTransform(Ogre::Vector3 & pos, Ogre::Quaternion & ori) const;
  Ray fixedRayToReference(
    const Ray & ray_fixed, const Ogre::Vector3 & ref_pos, const Ogre::Quaternion & ref_ori) const;
  CameraState fixedCameraToReference(
    const CameraState & cam_fixed,
    const Ogre::Vector3 & ref_pos,
    const Ogre::Quaternion & ref_ori) const;

  void syncPropertiesFromCore();
  void syncVisual();
  void publishPose();
  void publishTf();
  void maybePublishPeriodicTf();
  void maybePublishDuringDrag();
  void processPendingInputPose();

  TransformGizmoCore core_;
  std::unique_ptr<TransformGizmoVisual> visual_;
  GizmoHandle highlighted_handle_ = GizmoHandle::None;
  bool updating_properties_ = false;
  bool published_during_drag_ = false;
  std::chrono::steady_clock::time_point last_drag_publish_{};
  std::chrono::steady_clock::time_point last_tf_publish_{};

  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr publisher_;
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr tf_publisher_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr subscriber_;
  std::mutex input_mutex_;
  std::optional<geometry_msgs::msg::PoseStamped> pending_input_pose_;

  rviz_common::properties::RosTopicProperty * output_topic_prop_ = nullptr;
  rviz_common::properties::EnumProperty * publish_mode_prop_ = nullptr;
  rviz_common::properties::BoolProperty * publish_tf_prop_ = nullptr;
  rviz_common::properties::StringProperty * tf_child_frame_prop_ = nullptr;
  rviz_common::properties::FloatProperty * tf_rate_prop_ = nullptr;
  rviz_common::properties::RosTopicProperty * input_topic_prop_ = nullptr;
  rviz_common::properties::TfFrameProperty * reference_frame_prop_ = nullptr;
  rviz_common::properties::EnumProperty * mode_prop_ = nullptr;
  rviz_common::properties::EnumProperty * space_prop_ = nullptr;
  rviz_common::properties::FloatProperty * scale_prop_ = nullptr;
  rviz_common::properties::BoolProperty * snap_enabled_prop_ = nullptr;
  rviz_common::properties::FloatProperty * translate_snap_prop_ = nullptr;
  rviz_common::properties::FloatProperty * rotate_snap_prop_ = nullptr;
  rviz_common::properties::VectorProperty * position_prop_ = nullptr;
  rviz_common::properties::VectorProperty * rpy_prop_ = nullptr;
  rviz_common::properties::QuaternionProperty * quat_prop_ = nullptr;
};

}  // namespace arc_rviz_plugins
