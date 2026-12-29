#include "transform_gizmo_tool.h"
#include "transform_gizmo_display.h"

#include <cmath>
#include <limits>
#include <OgreCamera.h>
#include <OgreRay.h>
#include <OgreViewport.h>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/render_panel.hpp>
#include <rviz_common/view_controller.hpp>
#include <rviz_common/view_manager.hpp>
#include <rviz_rendering/render_window.hpp>

namespace arc_rviz_plugins
{

TransformGizmoTool::TransformGizmoTool()
{
  shortcut_key_ = 'g';
  access_all_keys_ = false;
}

void TransformGizmoTool::onInitialize()
{
  setName("Transform Gizmo");
}

void TransformGizmoTool::activate()
{
  setStatus("Transform Gizmo: drag handles | W: Translate, E: Rotate, L: Local/World, Shift: Invert Snap, Esc: Cancel");
}

void TransformGizmoTool::deactivate()
{
  if (active_display_) {
    active_display_->cancelDrag();
    active_display_->setHighlightedHandle(GizmoHandle::None);
    active_display_ = nullptr;
  }
  clearHover();
}

bool TransformGizmoTool::extractCameraAndRay(
  rviz_common::ViewportMouseEvent & event, CameraState & cam_fixed, Ray & ray_fixed) const
{
  if (!event.panel) { return false; }
  auto * rw = event.panel->getRenderWindow();
  if (!rw) { return false; }
  Ogre::Camera * cam = rviz_rendering::RenderWindowOgreAdapter::getOgreCamera(rw);
  Ogre::Viewport * vp = rviz_rendering::RenderWindowOgreAdapter::getOgreViewport(rw);
  if (!cam || !vp || vp->getActualWidth() <= 0 || vp->getActualHeight() <= 0) {
    return false;
  }

  const float dpr = static_cast<float>(std::max(1, event.device_pixel_ratio));
  const float nx = (static_cast<float>(event.x) * dpr) / static_cast<float>(vp->getActualWidth());
  const float ny = (static_cast<float>(event.y) * dpr) / static_cast<float>(vp->getActualHeight());
  const Ogre::Ray ogre_ray = cam->getCameraToViewportRay(nx, ny);

  const Ogre::Vector3 o = ogre_ray.getOrigin();
  const Ogre::Vector3 d = ogre_ray.getDirection().normalisedCopy();
  ray_fixed = {{o.x, o.y, o.z}, {d.x, d.y, d.z}};

  const Ogre::Vector3 cp = cam->getDerivedPosition();
  const Ogre::Vector3 cf = cam->getDerivedDirection().normalisedCopy();
  const Ogre::Vector3 cr = cam->getDerivedRight().normalisedCopy();
  const Ogre::Vector3 cu = cam->getDerivedUp().normalisedCopy();
  cam_fixed.position = {cp.x, cp.y, cp.z};
  cam_fixed.forward = {cf.x, cf.y, cf.z};
  cam_fixed.right = {cr.x, cr.y, cr.z};
  cam_fixed.up = {cu.x, cu.y, cu.z};
  cam_fixed.orthographic = (cam->getProjectionType() == Ogre::PT_ORTHOGRAPHIC);
  cam_fixed.fov_y_rad = cam->getFOVy().valueRadians();
  cam_fixed.ortho_height = cam->getOrthoWindowHeight();
  cam_fixed.viewport_height_px = static_cast<double>(vp->getActualHeight());
  return true;
}

std::pair<TransformGizmoDisplay *, HitResult> TransformGizmoTool::pickClosestGizmo(
  const Ray & ray_fixed, const CameraState & cam_fixed) const
{
  TransformGizmoDisplay * best_display = nullptr;
  HitResult best_hit{};
  for (auto * display : TransformGizmoDisplay::activeDisplays()) {
    const HitResult hit = display->hitTestFixedFrame(ray_fixed, cam_fixed);
    if (hit.hit() && hit.distance < best_hit.distance) {
      best_hit = hit;
      best_display = display;
    }
  }
  return {best_display, best_hit};
}

namespace
{
bool isDisplayActive(const TransformGizmoDisplay * display)
{
  if (!display) { return false; }
  const auto active = TransformGizmoDisplay::activeDisplays();
  return std::find(active.begin(), active.end(), display) != active.end();
}
}  // namespace

void TransformGizmoTool::clearHover()
{
  if (hovered_display_) {
    if (isDisplayActive(hovered_display_)) {
      hovered_display_->setHighlightedHandle(GizmoHandle::None);
    }
    hovered_display_ = nullptr;
  }
}

void TransformGizmoTool::updateStatusText(TransformGizmoDisplay * display)
{
  if (!display || !display->isDragging()) { return; }
  const DragFeedback & fb = display->dragFeedback();
  if (display->mode() == GizmoMode::Translate) {
    const Vec3 & d = fb.translation_delta;
    setStatus(QString("Translate d=(%1, %2, %3) m | Shift: Invert Snap | Esc: Cancel")
      .arg(d.x, 0, 'f', 3)
      .arg(d.y, 0, 'f', 3)
      .arg(d.z, 0, 'f', 3));
  } else {
    const double deg = fb.rotation_angle_rad * (180.0 / M_PI);
    setStatus(QString("Rotate dAngle=%1 deg | Shift: Invert Snap | Esc: Cancel")
      .arg(deg, 0, 'f', 1));
  }
}

int TransformGizmoTool::processMouseEvent(rviz_common::ViewportMouseEvent & event)
{
  // Validate pointers against active registry in case a display was deleted mid-session
  if (!isDisplayActive(active_display_)) {
    active_display_ = nullptr;
  }
  if (!isDisplayActive(hovered_display_)) {
    hovered_display_ = nullptr;
  }

  CameraState cam_fixed;
  Ray ray_fixed;
  const bool has_ray = extractCameraAndRay(event, cam_fixed, ray_fixed);

  // Active drag in progress
  if (active_display_) {
    if (event.leftUp()) {
      active_display_->endDrag();
      active_display_->setHighlightedHandle(GizmoHandle::None);
      active_display_ = nullptr;
      activate();
      return Render;
    }
    if (has_ray && event.left()) {
      active_display_->updateDragFixedFrame(ray_fixed, event.shift());
      updateStatusText(active_display_);
      return Render;
    }
    return Render;
  }

  // Left button press: try picking a gizmo handle
  if (has_ray && event.leftDown()) {
    auto [display, hit] = pickClosestGizmo(ray_fixed, cam_fixed);
    if (display && hit.hit()) {
      clearHover();
      if (display->beginDragFixedFrame(hit.handle, ray_fixed, cam_fixed)) {
        active_display_ = display;
        updateStatusText(active_display_);
        return Render;
      }
    }
  }

  // Hover feedback when no buttons are held
  if (has_ray && event.buttons_down == Qt::NoButton && event.type == QEvent::MouseMove) {
    auto [display, hit] = pickClosestGizmo(ray_fixed, cam_fixed);
    if (hovered_display_ && hovered_display_ != display) {
      hovered_display_->setHighlightedHandle(GizmoHandle::None);
    }
    hovered_display_ = display;
    if (hovered_display_ && hit.hit()) {
      hovered_display_->setHighlightedHandle(hit.handle);
      return Render;
    }
  }

  // Pass through empty-space drags, middle/right clicks, and wheel events to ViewController
  if (event.panel && event.panel->getViewController()) {
    event.panel->getViewController()->handleMouseEvent(event);
    return Render;
  }
  if (context_ && context_->getViewManager() && context_->getViewManager()->getCurrent()) {
    context_->getViewManager()->getCurrent()->handleMouseEvent(event);
    return Render;
  }
  return 0;
}

int TransformGizmoTool::processKeyEvent(
  QKeyEvent * event, rviz_common::RenderPanel * /*panel*/)
{
  if (!event || event->type() != QEvent::KeyPress) {
    return 0;
  }

  const auto displays = TransformGizmoDisplay::activeDisplays();
  if (event->key() == Qt::Key_Escape) {
    if (active_display_) {
      if (isDisplayActive(active_display_)) {
        active_display_->cancelDrag();
        active_display_->setHighlightedHandle(GizmoHandle::None);
      }
      active_display_ = nullptr;
      activate();
      return Render;
    }
    return 0;
  }

  // Block mode/space switches while a drag is actively in progress
  if (active_display_) {
    return 0;
  }

  if (event->key() == Qt::Key_W) {
    for (auto * d : displays) { d->setMode(GizmoMode::Translate); }
    setStatus("Transform Gizmo: Translate mode");
    return Render;
  }

  if (event->key() == Qt::Key_E) {
    for (auto * d : displays) { d->setMode(GizmoMode::Rotate); }
    setStatus("Transform Gizmo: Rotate mode");
    return Render;
  }

  if (event->key() == Qt::Key_L) {
    for (auto * d : displays) { d->toggleSpace(); }
    if (!displays.empty()) {
      setStatus(QString("Transform Gizmo: %1 space")
        .arg(displays.front()->space() == GizmoSpace::Local ? "Local" : "World"));
    }
    return Render;
  }

  return 0;
}

}  // namespace arc_rviz_plugins

PLUGINLIB_EXPORT_CLASS(arc_rviz_plugins::TransformGizmoTool, rviz_common::Tool)
