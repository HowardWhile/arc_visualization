#include "transform_gizmo_core.h"

#include <algorithm>
#include <cmath>

namespace arc_rviz_plugins
{

namespace
{
constexpr double kDegToRad = M_PI / 180.0;
constexpr double kRadToDeg = 180.0 / M_PI;
constexpr double kEps = 1e-9;

std::optional<double> intersectRayPlane(
  const Ray & ray, const Vec3 & plane_origin, const Vec3 & plane_normal)
{
  const double denom = ray.direction.dot(plane_normal);
  if (std::abs(denom) < 1e-6) {
    return std::nullopt;
  }
  const double t = (plane_origin - ray.origin).dot(plane_normal) / denom;
  if (t <= 0.0 || !std::isfinite(t)) {
    return std::nullopt;
  }
  return t;
}

struct ClosestRaySegment
{
  double ray_t = 0.0;
  double seg_s = 0.0;
  double dist = std::numeric_limits<double>::infinity();
};

ClosestRaySegment closestRayToSegment(const Ray & ray, const Vec3 & seg_a, const Vec3 & seg_b)
{
  const Vec3 u = ray.direction.normalized();
  const Vec3 v = seg_b - seg_a;
  const Vec3 w = ray.origin - seg_a;
  const double a = u.dot(u);
  const double b = u.dot(v);
  const double c = v.dot(v);
  const double d = u.dot(w);
  const double e = v.dot(w);
  const double denom = a * c - b * b;

  double sc = 0.0;
  double tc = 0.0;
  if (denom < 1e-12) {
    sc = 0.0;
    tc = (c > 1e-12) ? std::clamp(e / c, 0.0, 1.0) : 0.0;
  } else {
    tc = std::clamp((a * e - b * d) / denom, 0.0, 1.0);
    sc = (b * tc - d) / a;
  }
  if (sc < 0.0) {
    sc = 0.0;
    tc = (c > 1e-12) ? std::clamp(e / c, 0.0, 1.0) : 0.0;
  }
  const Vec3 p_ray = ray.origin + u * sc;
  const Vec3 p_seg = seg_a + v * tc;
  return {sc, tc, (p_ray - p_seg).length()};
}

std::optional<double> closestParamOnLineToRay(
  const Ray & ray, const Vec3 & line_origin, const Vec3 & line_dir)
{
  const Vec3 u = ray.direction.normalized();
  const Vec3 v = line_dir.normalized();
  const Vec3 w = ray.origin - line_origin;
  const double b = u.dot(v);
  const double denom = 1.0 - b * b;
  if (denom < 1e-6) {
    return std::nullopt;
  }
  const double d = u.dot(w);
  const double e = v.dot(w);
  const double line_t = (e - b * d) / denom;
  const double ray_t = (b * e - d) / denom;
  if (ray_t <= 0.0 || !std::isfinite(line_t)) {
    return std::nullopt;
  }
  return line_t;
}

int handleAxisIndex(GizmoHandle h)
{
  switch (h) {
    case GizmoHandle::TranslatePosX:
    case GizmoHandle::TranslateNegX:
    case GizmoHandle::RotateX:
      return 0;
    case GizmoHandle::TranslatePosY:
    case GizmoHandle::TranslateNegY:
    case GizmoHandle::RotateY:
      return 1;
    case GizmoHandle::TranslatePosZ:
    case GizmoHandle::TranslateNegZ:
    case GizmoHandle::RotateZ:
      return 2;
    default:
      return -1;
  }
}

bool isAxisTranslate(GizmoHandle h)
{
  return h == GizmoHandle::TranslatePosX || h == GizmoHandle::TranslatePosY ||
         h == GizmoHandle::TranslatePosZ || h == GizmoHandle::TranslateNegX ||
         h == GizmoHandle::TranslateNegY || h == GizmoHandle::TranslateNegZ;
}

bool isPlaneTranslate(GizmoHandle h)
{
  return h == GizmoHandle::TranslatePlaneXY || h == GizmoHandle::TranslatePlaneYZ ||
         h == GizmoHandle::TranslatePlaneXZ;
}

bool isRotateHandle(GizmoHandle h)
{
  return h == GizmoHandle::RotateX || h == GizmoHandle::RotateY || h == GizmoHandle::RotateZ;
}
}  // namespace

std::optional<Quat> TransformGizmoCore::normalizeQuat(const Quat & q)
{
  const double norm_sq = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  if (!std::isfinite(norm_sq) || norm_sq < 1e-18) {
    return std::nullopt;
  }
  const double inv = 1.0 / std::sqrt(norm_sq);
  return Quat{q.x * inv, q.y * inv, q.z * inv, q.w * inv};
}

Quat TransformGizmoCore::rpyDegToQuat(const RpyDeg & rpy)
{
  const double hr = 0.5 * rpy.roll * kDegToRad;
  const double hp = 0.5 * rpy.pitch * kDegToRad;
  const double hy = 0.5 * rpy.yaw * kDegToRad;
  const double cr = std::cos(hr), sr = std::sin(hr);
  const double cp = std::cos(hp), sp = std::sin(hp);
  const double cy = std::cos(hy), sy = std::sin(hy);
  return {
    sr * cp * cy - cr * sp * sy,
    cr * sp * cy + sr * cp * sy,
    cr * cp * sy - sr * sp * cy,
    cr * cp * cy + sr * sp * sy
  };
}

RpyDeg TransformGizmoCore::quatToRpyDeg(const Quat & q_in)
{
  const Quat q = normalizeQuat(q_in).value_or(Quat{});
  const double sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z);
  const double cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
  const double roll = std::atan2(sinr_cosp, cosr_cosp);

  const double sinp = std::clamp(2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0);
  const double pitch = std::asin(sinp);

  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  const double yaw = std::atan2(siny_cosp, cosy_cosp);

  return {roll * kRadToDeg, pitch * kRadToDeg, yaw * kRadToDeg};
}

double TransformGizmoCore::computeWorldScale(
  const Vec3 & gizmo_pos,
  const CameraState & cam,
  double scale_multiplier)
{
  const double mult = std::max(0.05, scale_multiplier);
  const double vp_h = std::max(1.0, cam.viewport_height_px);
  const double frac = GizmoGeometrySpec::kTargetScreenPx / vp_h;
  if (cam.orthographic) {
    return std::max(1e-4, cam.ortho_height * frac * mult);
  }
  const double depth = std::max(0.05, (gizmo_pos - cam.position).dot(cam.forward.normalized()));
  const double visible_height = 2.0 * depth * std::tan(0.5 * std::clamp(cam.fov_y_rad, 0.05, M_PI - 0.05));
  return std::max(1e-4, visible_height * frac * mult);
}

double TransformGizmoCore::applySnap(
  double value, double step, bool snap_enabled, bool shift_held)
{
  const bool effective_snap = snap_enabled != shift_held;
  if (!effective_snap || !std::isfinite(step) || step <= kEps) {
    return value;
  }
  return std::round(value / step) * step;
}

void TransformGizmoCore::setPose(const Pose & pose)
{
  pose_.position = pose.position;
  if (auto unit = normalizeQuat(pose.orientation)) {
    pose_.orientation = *unit;
  }
}

Vec3 TransformGizmoCore::axisDirection(int axis_index) const
{
  Vec3 base{1.0, 0.0, 0.0};
  if (axis_index == 1) { base = {0.0, 1.0, 0.0}; }
  else if (axis_index == 2) { base = {0.0, 0.0, 1.0}; }
  if (config_.space == GizmoSpace::Local) {
    return pose_.orientation.rotate(base).normalized();
  }
  return base;
}

HitResult TransformGizmoCore::hitTest(const Ray & ray_in, const CameraState & cam) const
{
  const Vec3 ray_dir = ray_in.direction.normalized();
  if (ray_dir.lengthSq() < 0.5) {
    return {};
  }
  const Ray ray{ray_in.origin, ray_dir};
  const double scale = computeWorldScale(pose_.position, cam, config_.scale_multiplier);
  const Vec3 o = pose_.position;
  const Vec3 axes[3] = {axisDirection(0), axisDirection(1), axisDirection(2)};

  HitResult best{};
  auto consider = [&](GizmoHandle handle, double dist) {
    if (dist > 0.0 && dist < best.distance) {
      best.handle = handle;
      best.distance = dist;
    }
  };

  if (config_.mode == GizmoMode::Translate) {
    // 1. Center camera-facing square
    const Vec3 cam_fwd = cam.forward.normalized();
    const Vec3 cam_right = cam.right.normalized();
    const Vec3 cam_up = cam.up.normalized();
    if (auto t = intersectRayPlane(ray, o, cam_fwd)) {
      const Vec3 rel = (ray.origin + ray.direction * (*t)) - o;
      const double half = GizmoGeometrySpec::kCenterHalfSize * scale;
      if (std::abs(rel.dot(cam_right)) <= half && std::abs(rel.dot(cam_up)) <= half) {
        // Center handle sits on top at the origin
        return {GizmoHandle::TranslateScreen, *t};
      }
    }

    // 2. Plane squares: XY (normal Z), YZ (normal X), XZ (normal Y)
    struct PlaneDef
    {
      int u_idx;
      int v_idx;
      int n_idx;
      GizmoHandle handle;
    };
    constexpr PlaneDef kPlanes[3] = {
      {0, 1, 2, GizmoHandle::TranslatePlaneXY},
      {1, 2, 0, GizmoHandle::TranslatePlaneYZ},
      {0, 2, 1, GizmoHandle::TranslatePlaneXZ},
    };
    const double pmin = GizmoGeometrySpec::kPlaneMin * scale;
    const double pmax = GizmoGeometrySpec::kPlaneMax * scale;
    for (const auto & p : kPlanes) {
      if (auto t = intersectRayPlane(ray, o, axes[p.n_idx])) {
        const Vec3 rel = (ray.origin + ray.direction * (*t)) - o;
        const double u = rel.dot(axes[p.u_idx]);
        const double v = rel.dot(axes[p.v_idx]);
        if (u >= pmin && u <= pmax && v >= pmin && v <= pmax) {
          consider(p.handle, *t);
        }
      }
    }

    // 3. Positive axis shafts + cones and negative floating cones
    constexpr GizmoHandle kPosHandles[3] = {
      GizmoHandle::TranslatePosX, GizmoHandle::TranslatePosY, GizmoHandle::TranslatePosZ};
    constexpr GizmoHandle kNegHandles[3] = {
      GizmoHandle::TranslateNegX, GizmoHandle::TranslateNegY, GizmoHandle::TranslateNegZ};
    const double pos_tol = 0.085 * scale;
    const double neg_tol = 0.095 * scale;
    for (int i = 0; i < 3; ++i) {
      const Vec3 a_pos = o + axes[i] * (GizmoGeometrySpec::kCenterHalfSize * scale);
      const Vec3 b_pos = o + axes[i] * (GizmoGeometrySpec::kAxisTotalLength * scale);
      const auto c_pos = closestRayToSegment(ray, a_pos, b_pos);
      if (c_pos.dist <= pos_tol) {
        consider(kPosHandles[i], c_pos.ray_t);
      }

      const Vec3 a_neg = o + axes[i] * (GizmoGeometrySpec::kNegConeBase * scale);
      const Vec3 b_neg = o + axes[i] * (GizmoGeometrySpec::kNegConeTip * scale);
      const auto c_neg = closestRayToSegment(ray, a_neg, b_neg);
      if (c_neg.dist <= neg_tol) {
        consider(kNegHandles[i], c_neg.ray_t);
      }
    }
  } else {
    // Rotate mode: 3 orthogonal rings
    constexpr GizmoHandle kRotHandles[3] = {
      GizmoHandle::RotateX, GizmoHandle::RotateY, GizmoHandle::RotateZ};
    const double radius = GizmoGeometrySpec::kRotateRadius * scale;
    const double ring_tol = 0.11 * scale;
    for (int i = 0; i < 3; ++i) {
      if (auto t = intersectRayPlane(ray, o, axes[i])) {
        const Vec3 rel = (ray.origin + ray.direction * (*t)) - o;
        if (std::abs(rel.length() - radius) <= ring_tol) {
          consider(kRotHandles[i], *t);
        }
      }
    }
  }

  return best;
}

bool TransformGizmoCore::beginDrag(
  GizmoHandle handle, const Ray & ray_in, const CameraState & cam)
{
  if (handle == GizmoHandle::None) {
    return false;
  }
  const Vec3 ray_dir = ray_in.direction.normalized();
  if (ray_dir.lengthSq() < 0.5) {
    return false;
  }
  const Ray ray{ray_in.origin, ray_dir};

  drag_start_pose_ = pose_;
  drag_ = {};
  drag_.handle = handle;
  drag_plane_origin_ = pose_.position;

  if (isAxisTranslate(handle)) {
    drag_axis_ = axisDirection(handleAxisIndex(handle));
    auto t = closestParamOnLineToRay(ray, drag_plane_origin_, drag_axis_);
    if (!t) { return false; }
    drag_start_axis_t_ = *t;
    drag_.active = true;
    return true;
  }

  if (isPlaneTranslate(handle)) {
    const int u_idx = (handle == GizmoHandle::TranslatePlaneYZ) ? 1 : 0;
    const int v_idx = (handle == GizmoHandle::TranslatePlaneXY) ? 1 : 2;
    const int n_idx = (handle == GizmoHandle::TranslatePlaneXY) ? 2 :
                      (handle == GizmoHandle::TranslatePlaneYZ) ? 0 : 1;
    drag_plane_u_ = axisDirection(u_idx);
    drag_plane_v_ = axisDirection(v_idx);
    drag_plane_normal_ = axisDirection(n_idx);
    auto t = intersectRayPlane(ray, drag_plane_origin_, drag_plane_normal_);
    if (!t) { return false; }
    drag_start_hit_ = ray.origin + ray.direction * (*t);
    drag_.active = true;
    return true;
  }

  if (handle == GizmoHandle::TranslateScreen) {
    drag_plane_normal_ = cam.forward.normalized();
    drag_plane_u_ = cam.right.normalized();
    drag_plane_v_ = drag_plane_normal_.cross(drag_plane_u_).normalized();
    auto t = intersectRayPlane(ray, drag_plane_origin_, drag_plane_normal_);
    if (!t) { return false; }
    drag_start_hit_ = ray.origin + ray.direction * (*t);
    drag_.active = true;
    return true;
  }

  if (isRotateHandle(handle)) {
    drag_axis_ = axisDirection(handleAxisIndex(handle));
    drag_plane_normal_ = drag_axis_;
    auto t = intersectRayPlane(ray, drag_plane_origin_, drag_plane_normal_);
    if (!t) { return false; }
    const Vec3 v0 = (ray.origin + ray.direction * (*t)) - drag_plane_origin_;
    if (v0.length() < 1e-6) { return false; }
    drag_.rotation_start_dir = v0.normalized();
    drag_last_rot_dir_ = drag_.rotation_start_dir;
    drag_accum_angle_rad_ = 0.0;
    drag_.rotation_axis = drag_axis_;
    drag_.rotation_angle_rad = 0.0;
    drag_.active = true;
    return true;
  }

  return false;
}

bool TransformGizmoCore::updateDrag(const Ray & ray_in, bool shift_held)
{
  if (!drag_.active) {
    return false;
  }
  const Vec3 ray_dir = ray_in.direction.normalized();
  if (ray_dir.lengthSq() < 0.5) {
    return false;
  }
  const Ray ray{ray_in.origin, ray_dir};

  if (isAxisTranslate(drag_.handle)) {
    auto t = closestParamOnLineToRay(ray, drag_plane_origin_, drag_axis_);
    if (!t) { return false; }
    const double delta_s = applySnap(
      *t - drag_start_axis_t_, config_.translate_snap_m, config_.snap_enabled, shift_held);
    const Vec3 delta = drag_axis_ * delta_s;
    pose_.position = drag_start_pose_.position + delta;
    drag_.translation_delta = delta;
    return true;
  }

  if (isPlaneTranslate(drag_.handle) || drag_.handle == GizmoHandle::TranslateScreen) {
    auto t = intersectRayPlane(ray, drag_plane_origin_, drag_plane_normal_);
    if (!t) { return false; }
    const Vec3 hit_pt = ray.origin + ray.direction * (*t);
    const Vec3 raw_delta = hit_pt - drag_start_hit_;
    const double du = applySnap(
      raw_delta.dot(drag_plane_u_), config_.translate_snap_m, config_.snap_enabled, shift_held);
    const double dv = applySnap(
      raw_delta.dot(drag_plane_v_), config_.translate_snap_m, config_.snap_enabled, shift_held);
    const Vec3 delta = drag_plane_u_ * du + drag_plane_v_ * dv;
    pose_.position = drag_start_pose_.position + delta;
    drag_.translation_delta = delta;
    return true;
  }

  if (isRotateHandle(drag_.handle)) {
    auto t = intersectRayPlane(ray, drag_plane_origin_, drag_plane_normal_);
    if (!t) { return false; }
    const Vec3 v1 = (ray.origin + ray.direction * (*t)) - drag_plane_origin_;
    if (v1.length() < 1e-6) { return false; }
    const Vec3 v1_n = v1.normalized();
    const double step = std::atan2(
      drag_axis_.dot(drag_last_rot_dir_.cross(v1_n)),
      std::clamp(drag_last_rot_dir_.dot(v1_n), -1.0, 1.0));
    drag_accum_angle_rad_ += step;
    drag_last_rot_dir_ = v1_n;
    const double angle = applySnap(
      drag_accum_angle_rad_, config_.rotate_snap_deg * kDegToRad, config_.snap_enabled, shift_held);
    const Quat dq = Quat::fromAxisAngle(drag_axis_, angle);
    pose_.orientation = normalizeQuat(dq * drag_start_pose_.orientation)
      .value_or(drag_start_pose_.orientation);
    drag_.rotation_angle_rad = angle;
    return true;
  }

  return false;
}

Pose TransformGizmoCore::endDrag()
{
  drag_.active = false;
  drag_.handle = GizmoHandle::None;
  return pose_;
}

Pose TransformGizmoCore::cancelDrag()
{
  if (drag_.active) {
    pose_ = drag_start_pose_;
  }
  drag_ = {};
  return pose_;
}

}  // namespace arc_rviz_plugins
