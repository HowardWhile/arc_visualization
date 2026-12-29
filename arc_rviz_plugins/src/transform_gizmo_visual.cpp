#include "transform_gizmo_visual.h"

#include <atomic>
#include <cmath>
#include <OgreMaterialManager.h>
#include <OgrePass.h>
#include <OgreRenderOperation.h>
#include <OgreRenderQueue.h>
#include <OgreTechnique.h>

namespace arc_rviz_plugins
{

namespace
{

std::atomic<uint64_t> g_material_counter{0};

Ogre::ColourValue colorForAxis(int axis, float alpha, bool highlighted)
{
  if (highlighted) {
    return Ogre::ColourValue(1.0f, 0.90f, 0.15f, alpha);
  }
  if (axis == 0) { return Ogre::ColourValue(0.95f, 0.16f, 0.16f, alpha); }
  if (axis == 1) { return Ogre::ColourValue(0.12f, 0.88f, 0.20f, alpha); }
  return Ogre::ColourValue(0.16f, 0.30f, 0.98f, alpha);
}

void buildOrthonormalBasis(const Ogre::Vector3 & axis, Ogre::Vector3 & u, Ogre::Vector3 & v)
{
  const Ogre::Vector3 ref = (std::abs(axis.z) < 0.9f)
    ? Ogre::Vector3::UNIT_Z
    : Ogre::Vector3::UNIT_X;
  u = axis.crossProduct(ref).normalisedCopy();
  v = axis.crossProduct(u).normalisedCopy();
}

void appendCylinder(
  Ogre::ManualObject * obj,
  const Ogre::Vector3 & start,
  const Ogre::Vector3 & end,
  float radius,
  const Ogre::ColourValue & color,
  int segments = 12)
{
  const Ogre::Vector3 dir = (end - start).normalisedCopy();
  Ogre::Vector3 u, v;
  buildOrthonormalBasis(dir, u, v);
  for (int i = 0; i < segments; ++i) {
    const float a0 = static_cast<float>(2.0 * M_PI * i / segments);
    const float a1 = static_cast<float>(2.0 * M_PI * (i + 1) / segments);
    const Ogre::Vector3 n0 = u * std::cos(a0) + v * std::sin(a0);
    const Ogre::Vector3 n1 = u * std::cos(a1) + v * std::sin(a1);
    const Ogre::Vector3 p00 = start + n0 * radius;
    const Ogre::Vector3 p01 = start + n1 * radius;
    const Ogre::Vector3 p10 = end + n0 * radius;
    const Ogre::Vector3 p11 = end + n1 * radius;

    obj->position(p00); obj->colour(color);
    obj->position(p10); obj->colour(color);
    obj->position(p11); obj->colour(color);

    obj->position(p00); obj->colour(color);
    obj->position(p11); obj->colour(color);
    obj->position(p01); obj->colour(color);
  }
}

void appendCone(
  Ogre::ManualObject * obj,
  const Ogre::Vector3 & base,
  const Ogre::Vector3 & tip,
  float radius,
  const Ogre::ColourValue & color,
  int segments = 18)
{
  const Ogre::Vector3 dir = (tip - base).normalisedCopy();
  Ogre::Vector3 u, v;
  buildOrthonormalBasis(dir, u, v);
  for (int i = 0; i < segments; ++i) {
    const float a0 = static_cast<float>(2.0 * M_PI * i / segments);
    const float a1 = static_cast<float>(2.0 * M_PI * (i + 1) / segments);
    const Ogre::Vector3 p0 = base + (u * std::cos(a0) + v * std::sin(a0)) * radius;
    const Ogre::Vector3 p1 = base + (u * std::cos(a1) + v * std::sin(a1)) * radius;

    // Cone side
    obj->position(p0); obj->colour(color);
    obj->position(tip); obj->colour(color);
    obj->position(p1); obj->colour(color);

    // Base cap
    obj->position(base); obj->colour(color);
    obj->position(p1); obj->colour(color);
    obj->position(p0); obj->colour(color);
  }
}

void appendQuad(
  Ogre::ManualObject * obj,
  const Ogre::Vector3 & p0,
  const Ogre::Vector3 & p1,
  const Ogre::Vector3 & p2,
  const Ogre::Vector3 & p3,
  const Ogre::ColourValue & color)
{
  obj->position(p0); obj->colour(color);
  obj->position(p1); obj->colour(color);
  obj->position(p2); obj->colour(color);

  obj->position(p0); obj->colour(color);
  obj->position(p2); obj->colour(color);
  obj->position(p3); obj->colour(color);
}

void appendQuadOutline(
  Ogre::ManualObject * line_obj,
  const Ogre::Vector3 & p0,
  const Ogre::Vector3 & p1,
  const Ogre::Vector3 & p2,
  const Ogre::Vector3 & p3,
  const Ogre::ColourValue & color)
{
  line_obj->position(p0); line_obj->colour(color);
  line_obj->position(p1); line_obj->colour(color);
  line_obj->position(p1); line_obj->colour(color);
  line_obj->position(p2); line_obj->colour(color);
  line_obj->position(p2); line_obj->colour(color);
  line_obj->position(p3); line_obj->colour(color);
  line_obj->position(p3); line_obj->colour(color);
  line_obj->position(p0); line_obj->colour(color);
}

void appendTorusRing(
  Ogre::ManualObject * obj,
  const Ogre::Vector3 & axis,
  float major_radius,
  float minor_radius,
  const Ogre::ColourValue & color,
  int major_segments = 56,
  int minor_segments = 8)
{
  Ogre::Vector3 u, v;
  buildOrthonormalBasis(axis.normalisedCopy(), u, v);
  const Ogre::Vector3 n = axis.normalisedCopy();

  auto ringPoint = [&](int i, int j) {
    const float theta = static_cast<float>(2.0 * M_PI * i / major_segments);
    const float phi = static_cast<float>(2.0 * M_PI * j / minor_segments);
    const Ogre::Vector3 radial = u * std::cos(theta) + v * std::sin(theta);
    return radial * (major_radius + minor_radius * std::cos(phi)) + n * (minor_radius * std::sin(phi));
  };

  for (int i = 0; i < major_segments; ++i) {
    for (int j = 0; j < minor_segments; ++j) {
      const Ogre::Vector3 p00 = ringPoint(i, j);
      const Ogre::Vector3 p10 = ringPoint(i + 1, j);
      const Ogre::Vector3 p11 = ringPoint(i + 1, j + 1);
      const Ogre::Vector3 p01 = ringPoint(i, j + 1);
      appendQuad(obj, p00, p10, p11, p01, color);
    }
  }
}

}  // namespace

TransformGizmoVisual::TransformGizmoVisual(
  Ogre::SceneManager * scene_manager, Ogre::SceneNode * parent_node)
: scene_manager_(scene_manager)
{
  root_node_ = parent_node->createChildSceneNode();

  const uint64_t id = g_material_counter.fetch_add(1);
  material_name_ = "arc_rviz_plugins_transform_gizmo_mat_" + std::to_string(id);
  material_ = Ogre::MaterialManager::getSingleton().create(
    material_name_, Ogre::ResourceGroupManager::DEFAULT_RESOURCE_GROUP_NAME);
  material_->setReceiveShadows(false);
  Ogre::Technique * tech = material_->getTechnique(0);
  Ogre::Pass * pass = tech->getPass(0);
  pass->setLightingEnabled(false);
  pass->setDepthCheckEnabled(false);
  pass->setDepthWriteEnabled(false);
  pass->setSceneBlending(Ogre::SBT_TRANSPARENT_ALPHA);
  pass->setCullingMode(Ogre::CULL_NONE);
  pass->setVertexColourTracking(Ogre::TVC_DIFFUSE);

  solid_obj_ = scene_manager_->createManualObject();
  solid_obj_->setDynamic(true);
  solid_obj_->setRenderQueueGroup(Ogre::RENDER_QUEUE_OVERLAY - 1);
  root_node_->attachObject(solid_obj_);

  line_obj_ = scene_manager_->createManualObject();
  line_obj_->setDynamic(true);
  line_obj_->setRenderQueueGroup(Ogre::RENDER_QUEUE_OVERLAY - 1);
  root_node_->attachObject(line_obj_);
}

TransformGizmoVisual::~TransformGizmoVisual()
{
  if (root_node_) {
    if (solid_obj_) {
      root_node_->detachObject(solid_obj_);
      scene_manager_->destroyManualObject(solid_obj_);
      solid_obj_ = nullptr;
    }
    if (line_obj_) {
      root_node_->detachObject(line_obj_);
      scene_manager_->destroyManualObject(line_obj_);
      line_obj_ = nullptr;
    }
    scene_manager_->destroySceneNode(root_node_);
    root_node_ = nullptr;
  }
  if (material_) {
    Ogre::MaterialManager::getSingleton().remove(material_name_);
    material_.reset();
  }
}

void TransformGizmoVisual::setVisible(bool visible)
{
  visible_ = visible;
  if (root_node_) {
    root_node_->setVisible(visible);
  }
}

void TransformGizmoVisual::update(
  const Ogre::Vector3 & world_position,
  const Ogre::Quaternion & gizmo_orientation,
  double world_scale,
  GizmoMode mode,
  GizmoHandle highlighted_handle,
  const DragFeedback & drag_feedback,
  const Ogre::Vector3 & camera_right,
  const Ogre::Vector3 & camera_up)
{
  if (!root_node_) { return; }
  root_node_->setPosition(world_position);
  root_node_->setOrientation(gizmo_orientation);
  const float s = static_cast<float>(std::max(1e-4, world_scale));
  root_node_->setScale(s, s, s);
  root_node_->setVisible(visible_);
  if (!visible_) { return; }

  rebuildGeometry(mode, highlighted_handle, drag_feedback, gizmo_orientation, camera_right, camera_up);
}

void TransformGizmoVisual::rebuildGeometry(
  GizmoMode mode,
  GizmoHandle highlighted_handle,
  const DragFeedback & drag_feedback,
  const Ogre::Quaternion & gizmo_orientation,
  const Ogre::Vector3 & camera_right,
  const Ogre::Vector3 & camera_up)
{
  solid_obj_->clear();
  line_obj_->clear();

  solid_obj_->begin(material_name_, Ogre::RenderOperation::OT_TRIANGLE_LIST);
  line_obj_->begin(material_name_, Ogre::RenderOperation::OT_LINE_LIST);

  const Ogre::Vector3 axes[3] = {
    Ogre::Vector3::UNIT_X,
    Ogre::Vector3::UNIT_Y,
    Ogre::Vector3::UNIT_Z
  };

  if (mode == GizmoMode::Translate) {
    constexpr GizmoHandle kPosHandles[3] = {
      GizmoHandle::TranslatePosX, GizmoHandle::TranslatePosY, GizmoHandle::TranslatePosZ};
    constexpr GizmoHandle kNegHandles[3] = {
      GizmoHandle::TranslateNegX, GizmoHandle::TranslateNegY, GizmoHandle::TranslateNegZ};

    const float shaft_len = static_cast<float>(GizmoGeometrySpec::kShaftLength);
    const float total_len = static_cast<float>(GizmoGeometrySpec::kAxisTotalLength);
    const float cone_r = static_cast<float>(GizmoGeometrySpec::kConeRadius);
    const float neg_base = static_cast<float>(GizmoGeometrySpec::kNegConeBase);
    const float neg_tip = static_cast<float>(GizmoGeometrySpec::kNegConeTip);

    // 1. Positive shafts + cones, and negative floating cones (Isaac Sim style)
    for (int i = 0; i < 3; ++i) {
      const bool pos_hi = (highlighted_handle == kPosHandles[i]);
      const bool neg_hi = (highlighted_handle == kNegHandles[i]);
      const Ogre::ColourValue pos_col = colorForAxis(i, 1.0f, pos_hi);
      const Ogre::ColourValue neg_col = colorForAxis(i, 1.0f, neg_hi);

      appendCylinder(solid_obj_, Ogre::Vector3::ZERO, axes[i] * shaft_len, 0.015f, pos_col);
      appendCone(solid_obj_, axes[i] * shaft_len, axes[i] * total_len, cone_r, pos_col);
      appendCone(solid_obj_, axes[i] * neg_base, axes[i] * neg_tip, cone_r, neg_col);
    }

    // 2. Translucent plane squares: XY (blue/Z), YZ (red/X), XZ (green/Y)
    struct PlaneVisual
    {
      int u_idx;
      int v_idx;
      int color_axis;
      GizmoHandle handle;
    };
    constexpr PlaneVisual kPlanes[3] = {
      {0, 1, 2, GizmoHandle::TranslatePlaneXY},
      {1, 2, 0, GizmoHandle::TranslatePlaneYZ},
      {0, 2, 1, GizmoHandle::TranslatePlaneXZ},
    };
    const float pmin = static_cast<float>(GizmoGeometrySpec::kPlaneMin);
    const float pmax = static_cast<float>(GizmoGeometrySpec::kPlaneMax);
    for (const auto & p : kPlanes) {
      const bool hi = (highlighted_handle == p.handle);
      const Ogre::ColourValue fill = colorForAxis(p.color_axis, hi ? 0.72f : 0.40f, hi);
      const Ogre::ColourValue edge = colorForAxis(p.color_axis, hi ? 1.0f : 0.85f, hi);
      const Ogre::Vector3 p0 = axes[p.u_idx] * pmin + axes[p.v_idx] * pmin;
      const Ogre::Vector3 p1 = axes[p.u_idx] * pmax + axes[p.v_idx] * pmin;
      const Ogre::Vector3 p2 = axes[p.u_idx] * pmax + axes[p.v_idx] * pmax;
      const Ogre::Vector3 p3 = axes[p.u_idx] * pmin + axes[p.v_idx] * pmax;
      appendQuad(solid_obj_, p0, p1, p2, p3, fill);
      appendQuadOutline(line_obj_, p0, p1, p2, p3, edge);
    }

    // 3. Center camera-facing grey translucent square
    const Ogre::Quaternion inv_q = gizmo_orientation.Inverse();
    const Ogre::Vector3 local_r = (inv_q * camera_right).normalisedCopy();
    const Ogre::Vector3 local_u = (inv_q * camera_up).normalisedCopy();
    const float ch = static_cast<float>(GizmoGeometrySpec::kCenterHalfSize);
    const bool center_hi = (highlighted_handle == GizmoHandle::TranslateScreen);
    const Ogre::ColourValue c_fill = center_hi
      ? Ogre::ColourValue(1.0f, 0.90f, 0.15f, 0.75f)
      : Ogre::ColourValue(0.55f, 0.55f, 0.55f, 0.48f);
    const Ogre::ColourValue c_edge = center_hi
      ? Ogre::ColourValue(1.0f, 0.95f, 0.30f, 1.0f)
      : Ogre::ColourValue(0.75f, 0.75f, 0.75f, 0.85f);
    const Ogre::Vector3 c0 = -local_r * ch - local_u * ch;
    const Ogre::Vector3 c1 =  local_r * ch - local_u * ch;
    const Ogre::Vector3 c2 =  local_r * ch + local_u * ch;
    const Ogre::Vector3 c3 = -local_r * ch + local_u * ch;
    appendQuad(solid_obj_, c0, c1, c2, c3, c_fill);
    appendQuadOutline(line_obj_, c0, c1, c2, c3, c_edge);
  } else {
    // Rotate mode: 3 orthogonal thin torus rings
    constexpr GizmoHandle kRotHandles[3] = {
      GizmoHandle::RotateX, GizmoHandle::RotateY, GizmoHandle::RotateZ};
    const float radius = static_cast<float>(GizmoGeometrySpec::kRotateRadius);
    for (int i = 0; i < 3; ++i) {
      const bool hi = (highlighted_handle == kRotHandles[i]);
      const Ogre::ColourValue col = colorForAxis(i, hi ? 1.0f : 0.92f, hi);
      appendTorusRing(solid_obj_, axes[i], radius, hi ? 0.024f : 0.017f, col);
    }

    // Active rotation angle sector + radial lines
    if (drag_feedback.active && std::abs(drag_feedback.rotation_angle_rad) > 1e-4) {
      const Ogre::Quaternion inv_q = gizmo_orientation.Inverse();
      const Ogre::Vector3 local_axis = (inv_q * Ogre::Vector3(
        static_cast<float>(drag_feedback.rotation_axis.x),
        static_cast<float>(drag_feedback.rotation_axis.y),
        static_cast<float>(drag_feedback.rotation_axis.z))).normalisedCopy();
      const Ogre::Vector3 start_dir = (inv_q * Ogre::Vector3(
        static_cast<float>(drag_feedback.rotation_start_dir.x),
        static_cast<float>(drag_feedback.rotation_start_dir.y),
        static_cast<float>(drag_feedback.rotation_start_dir.z))).normalisedCopy();

      const Ogre::ColourValue sector_col(1.0f, 0.90f, 0.15f, 0.32f);
      const Ogre::ColourValue ray_col(1.0f, 0.95f, 0.35f, 0.95f);
      const int steps = std::max(4, static_cast<int>(std::ceil(std::abs(drag_feedback.rotation_angle_rad) / 0.08)));
      const float r_sector = radius * 0.96f;

      for (int i = 0; i < steps; ++i) {
        const float a0 = static_cast<float>(drag_feedback.rotation_angle_rad * i / steps);
        const float a1 = static_cast<float>(drag_feedback.rotation_angle_rad * (i + 1) / steps);
        const Ogre::Vector3 p0 = Ogre::Quaternion(Ogre::Radian(a0), local_axis) * start_dir * r_sector;
        const Ogre::Vector3 p1 = Ogre::Quaternion(Ogre::Radian(a1), local_axis) * start_dir * r_sector;
        solid_obj_->position(Ogre::Vector3::ZERO); solid_obj_->colour(sector_col);
        solid_obj_->position(p0); solid_obj_->colour(sector_col);
        solid_obj_->position(p1); solid_obj_->colour(sector_col);
      }

      const Ogre::Vector3 p_start = start_dir * radius;
      const Ogre::Vector3 p_end =
        Ogre::Quaternion(Ogre::Radian(static_cast<float>(drag_feedback.rotation_angle_rad)), local_axis) *
        start_dir * radius;
      line_obj_->position(Ogre::Vector3::ZERO); line_obj_->colour(ray_col);
      line_obj_->position(p_start); line_obj_->colour(ray_col);
      line_obj_->position(Ogre::Vector3::ZERO); line_obj_->colour(ray_col);
      line_obj_->position(p_end); line_obj_->colour(ray_col);
    }
  }

  // Ensure ManualObject always has at least one vertex in line_obj_ if empty to avoid Ogre warnings
  if (mode == GizmoMode::Rotate && (!drag_feedback.active || std::abs(drag_feedback.rotation_angle_rad) <= 1e-4)) {
    line_obj_->position(Ogre::Vector3::ZERO); line_obj_->colour(Ogre::ColourValue(0, 0, 0, 0));
    line_obj_->position(Ogre::Vector3::ZERO); line_obj_->colour(Ogre::ColourValue(0, 0, 0, 0));
  }

  solid_obj_->end();
  line_obj_->end();
}

}  // namespace arc_rviz_plugins
