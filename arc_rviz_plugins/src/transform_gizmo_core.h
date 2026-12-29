#pragma once

#include <cmath>
#include <limits>
#include <optional>

namespace arc_rviz_plugins
{

struct Vec3
{
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;

  Vec3 operator+(const Vec3 & o) const { return {x + o.x, y + o.y, z + o.z}; }
  Vec3 operator-(const Vec3 & o) const { return {x - o.x, y - o.y, z - o.z}; }
  Vec3 operator-() const { return {-x, -y, -z}; }
  Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
  Vec3 operator/(double s) const { return {x / s, y / s, z / s}; }

  double dot(const Vec3 & o) const { return x * o.x + y * o.y + z * o.z; }
  Vec3 cross(const Vec3 & o) const
  {
    return {
      y * o.z - z * o.y,
      z * o.x - x * o.z,
      x * o.y - y * o.x
    };
  }
  double lengthSq() const { return dot(*this); }
  double length() const { return std::sqrt(lengthSq()); }
  Vec3 normalized() const
  {
    const double len = length();
    if (len < 1e-12) { return {0.0, 0.0, 0.0}; }
    return *this / len;
  }
};

struct Quat
{
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double w = 1.0;

  Quat operator*(const Quat & o) const
  {
    return {
      w * o.x + x * o.w + y * o.z - z * o.y,
      w * o.y - x * o.z + y * o.w + z * o.x,
      w * o.z + x * o.y - y * o.x + z * o.w,
      w * o.w - x * o.x - y * o.y - z * o.z
    };
  }

  Quat conjugate() const { return {-x, -y, -z, w}; }

  Vec3 rotate(const Vec3 & v) const
  {
    const Vec3 qv{x, y, z};
    const Vec3 t = qv.cross(v) * 2.0;
    return v + t * w + qv.cross(t);
  }

  static Quat fromAxisAngle(const Vec3 & axis, double angle_rad)
  {
    const Vec3 n = axis.normalized();
    const double half = 0.5 * angle_rad;
    const double s = std::sin(half);
    return {n.x * s, n.y * s, n.z * s, std::cos(half)};
  }
};

struct Pose
{
  Vec3 position{};
  Quat orientation{};
};

struct RpyDeg
{
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
};

struct Ray
{
  Vec3 origin{};
  Vec3 direction{0.0, 0.0, -1.0};
};

struct CameraState
{
  Vec3 position{0.0, 0.0, 5.0};
  Vec3 forward{0.0, 0.0, -1.0};
  Vec3 right{1.0, 0.0, 0.0};
  Vec3 up{0.0, 1.0, 0.0};
  bool orthographic = false;
  double fov_y_rad = 0.7853981633974483;  // 45 deg
  double ortho_height = 2.0;
  double viewport_height_px = 600.0;
};

enum class GizmoMode
{
  Translate,
  Rotate
};

enum class GizmoSpace
{
  Local,
  World
};

enum class GizmoHandle
{
  None,
  TranslatePosX,
  TranslatePosY,
  TranslatePosZ,
  TranslateNegX,
  TranslateNegY,
  TranslateNegZ,
  TranslatePlaneXY,
  TranslatePlaneYZ,
  TranslatePlaneXZ,
  TranslateScreen,
  RotateX,
  RotateY,
  RotateZ
};

struct GizmoConfig
{
  GizmoMode mode = GizmoMode::Translate;
  GizmoSpace space = GizmoSpace::Local;
  double scale_multiplier = 1.0;
  bool snap_enabled = true;
  double translate_snap_m = 0.05;
  double rotate_snap_deg = 15.0;
};

struct HitResult
{
  GizmoHandle handle = GizmoHandle::None;
  double distance = std::numeric_limits<double>::infinity();
  bool hit() const { return handle != GizmoHandle::None; }
};

struct DragFeedback
{
  bool active = false;
  GizmoHandle handle = GizmoHandle::None;
  Vec3 translation_delta{};
  double rotation_angle_rad = 0.0;
  Vec3 rotation_start_dir{1.0, 0.0, 0.0};
  Vec3 rotation_axis{0.0, 0.0, 1.0};
};

struct GizmoGeometrySpec
{
  static constexpr double kShaftLength = 0.82;
  static constexpr double kConeLength = 0.22;
  static constexpr double kConeRadius = 0.075;
  static constexpr double kAxisTotalLength = kShaftLength + kConeLength;
  static constexpr double kNegConeBase = -0.82;
  static constexpr double kNegConeTip = -(0.82 + kConeLength);
  static constexpr double kPlaneMin = 0.26;
  static constexpr double kPlaneMax = 0.54;
  static constexpr double kCenterHalfSize = 0.12;
  static constexpr double kRotateRadius = 1.0;
  static constexpr double kTargetScreenPx = 120.0;
};

class TransformGizmoCore
{
public:
  static std::optional<Quat> normalizeQuat(const Quat & q);
  static Quat rpyDegToQuat(const RpyDeg & rpy);
  static RpyDeg quatToRpyDeg(const Quat & q);
  static double computeWorldScale(
    const Vec3 & gizmo_pos,
    const CameraState & cam,
    double scale_multiplier);
  static double applySnap(double value, double step, bool snap_enabled, bool shift_held);

  const Pose & pose() const { return pose_; }
  void setPose(const Pose & pose);

  const GizmoConfig & config() const { return config_; }
  void setConfig(const GizmoConfig & config) { config_ = config; }

  Vec3 axisDirection(int axis_index) const;

  HitResult hitTest(const Ray & ray, const CameraState & cam) const;

  bool beginDrag(GizmoHandle handle, const Ray & ray, const CameraState & cam);
  bool updateDrag(const Ray & ray, bool shift_held);
  Pose endDrag();
  Pose cancelDrag();

  bool isDragging() const { return drag_.active; }
  const DragFeedback & feedback() const { return drag_; }

private:
  Pose pose_{};
  GizmoConfig config_{};
  DragFeedback drag_{};

  Pose drag_start_pose_{};
  Vec3 drag_plane_origin_{};
  Vec3 drag_plane_normal_{0.0, 0.0, 1.0};
  Vec3 drag_plane_u_{1.0, 0.0, 0.0};
  Vec3 drag_plane_v_{0.0, 1.0, 0.0};
  Vec3 drag_axis_{1.0, 0.0, 0.0};
  Vec3 drag_start_hit_{};
  Vec3 drag_last_rot_dir_{1.0, 0.0, 0.0};
  double drag_accum_angle_rad_ = 0.0;
  double drag_start_axis_t_ = 0.0;
};

}  // namespace arc_rviz_plugins
