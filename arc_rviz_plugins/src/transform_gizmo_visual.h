#pragma once

#include <string>

#include <OgreColourValue.h>
#include <OgreMaterial.h>
#include <OgreManualObject.h>
#include <OgreSceneManager.h>
#include <OgreSceneNode.h>

#include "transform_gizmo_core.h"

namespace arc_rviz_plugins
{

class TransformGizmoVisual
{
public:
  TransformGizmoVisual(Ogre::SceneManager * scene_manager, Ogre::SceneNode * parent_node);
  ~TransformGizmoVisual();

  TransformGizmoVisual(const TransformGizmoVisual &) = delete;
  TransformGizmoVisual & operator=(const TransformGizmoVisual &) = delete;

  void setVisible(bool visible);

  void update(
    const Ogre::Vector3 & world_position,
    const Ogre::Quaternion & gizmo_orientation,
    double world_scale,
    GizmoMode mode,
    GizmoHandle highlighted_handle,
    const DragFeedback & drag_feedback,
    const Ogre::Vector3 & camera_right,
    const Ogre::Vector3 & camera_up);

private:
  void rebuildGeometry(
    GizmoMode mode,
    GizmoHandle highlighted_handle,
    const DragFeedback & drag_feedback,
    const Ogre::Quaternion & gizmo_orientation,
    const Ogre::Vector3 & camera_right,
    const Ogre::Vector3 & camera_up);

  Ogre::SceneManager * scene_manager_ = nullptr;
  Ogre::SceneNode * root_node_ = nullptr;
  Ogre::ManualObject * solid_obj_ = nullptr;
  Ogre::ManualObject * line_obj_ = nullptr;
  Ogre::MaterialPtr material_;
  std::string material_name_;
  bool visible_ = true;
};

}  // namespace arc_rviz_plugins
