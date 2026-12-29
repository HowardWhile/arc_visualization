#pragma once

#include <QKeyEvent>
#include <rviz_common/tool.hpp>
#include <rviz_common/viewport_mouse_event.hpp>

#include "transform_gizmo_core.h"

namespace arc_rviz_plugins
{

class TransformGizmoDisplay;

class TransformGizmoTool : public rviz_common::Tool
{
  Q_OBJECT

public:
  TransformGizmoTool();
  ~TransformGizmoTool() override = default;

  void onInitialize() override;
  void activate() override;
  void deactivate() override;

  int processMouseEvent(rviz_common::ViewportMouseEvent & event) override;
  int processKeyEvent(QKeyEvent * event, rviz_common::RenderPanel * panel) override;

private:
  bool extractCameraAndRay(
    rviz_common::ViewportMouseEvent & event, CameraState & cam_fixed, Ray & ray_fixed) const;
  std::pair<TransformGizmoDisplay *, HitResult> pickClosestGizmo(
    const Ray & ray_fixed, const CameraState & cam_fixed) const;
  void clearHover();
  void updateStatusText(TransformGizmoDisplay * display);

  TransformGizmoDisplay * hovered_display_ = nullptr;
  TransformGizmoDisplay * active_display_ = nullptr;
};

}  // namespace arc_rviz_plugins
