#include "transform_gizmo_core.h"

#include <gtest/gtest.h>
#include <cmath>

using arc_rviz_plugins::CameraState;
using arc_rviz_plugins::GizmoConfig;
using arc_rviz_plugins::GizmoHandle;
using arc_rviz_plugins::GizmoMode;
using arc_rviz_plugins::GizmoSpace;
using arc_rviz_plugins::Pose;
using arc_rviz_plugins::Quat;
using arc_rviz_plugins::Ray;
using arc_rviz_plugins::RpyDeg;
using arc_rviz_plugins::TransformGizmoCore;
using arc_rviz_plugins::Vec3;

namespace
{
constexpr double kTol = 1e-5;
}  // namespace

TEST(TransformGizmoCoreTest, NormalizesQuaternionsAndRejectsZeroQuaternion)
{
  auto unit = TransformGizmoCore::normalizeQuat({0.0, 0.0, 2.0, 2.0});
  ASSERT_TRUE(unit.has_value());
  EXPECT_NEAR(unit->x, 0.0, kTol);
  EXPECT_NEAR(unit->y, 0.0, kTol);
  EXPECT_NEAR(unit->z, std::sqrt(0.5), kTol);
  EXPECT_NEAR(unit->w, std::sqrt(0.5), kTol);

  auto zero = TransformGizmoCore::normalizeQuat({0.0, 0.0, 0.0, 0.0});
  EXPECT_FALSE(zero.has_value());
}

TEST(TransformGizmoCoreTest, ConvertsRpyDegreesAndQuaternionBidirectionally)
{
  const RpyDeg input{30.0, -20.0, 90.0};
  const Quat q = TransformGizmoCore::rpyDegToQuat(input);
  const double norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  EXPECT_NEAR(norm, 1.0, kTol);

  const RpyDeg roundtrip = TransformGizmoCore::quatToRpyDeg(q);
  EXPECT_NEAR(roundtrip.roll, input.roll, 1e-3);
  EXPECT_NEAR(roundtrip.pitch, input.pitch, 1e-3);
  EXPECT_NEAR(roundtrip.yaw, input.yaw, 1e-3);

  // Known-good 90 deg yaw about Z: (0, 0, sin(45), cos(45))
  const Quat qz = TransformGizmoCore::rpyDegToQuat({0.0, 0.0, 90.0});
  EXPECT_NEAR(qz.x, 0.0, kTol);
  EXPECT_NEAR(qz.y, 0.0, kTol);
  EXPECT_NEAR(qz.z, std::sqrt(0.5), kTol);
  EXPECT_NEAR(qz.w, std::sqrt(0.5), kTol);
}

TEST(TransformGizmoCoreTest, SnapsByDefaultAndInvertsWhenShiftHeld)
{
  // Snap enabled, Shift not held -> snaps to 0.05m increments
  EXPECT_NEAR(TransformGizmoCore::applySnap(0.13, 0.05, true, false), 0.15, kTol);
  EXPECT_NEAR(TransformGizmoCore::applySnap(-0.12, 0.05, true, false), -0.10, kTol);
  // Snap enabled, Shift held -> continuous (no snap)
  EXPECT_NEAR(TransformGizmoCore::applySnap(0.13, 0.05, true, true), 0.13, kTol);
  // Snap disabled, Shift held -> snaps
  EXPECT_NEAR(TransformGizmoCore::applySnap(0.13, 0.05, false, true), 0.15, kTol);
  // Non-positive step -> never snaps
  EXPECT_NEAR(TransformGizmoCore::applySnap(0.13, 0.0, true, false), 0.13, kTol);
}

TEST(TransformGizmoCoreTest, ComputesConstantScreenSpaceWorldScale)
{
  CameraState cam;
  cam.position = {0.0, 0.0, 10.0};
  cam.forward = {0.0, 0.0, -1.0};
  cam.orthographic = false;
  cam.fov_y_rad = M_PI / 2.0;  // 90 deg -> full height at dist d is 2*d
  cam.viewport_height_px = 600.0;

  const double s_near = TransformGizmoCore::computeWorldScale({0.0, 0.0, 5.0}, cam, 1.0);
  const double s_far = TransformGizmoCore::computeWorldScale({0.0, 0.0, 0.0}, cam, 1.0);
  // At dist 5, visible height = 10 -> 120/600 * 10 = 2.0
  EXPECT_NEAR(s_near, 2.0, kTol);
  // Twice the distance -> twice the world scale
  EXPECT_NEAR(s_far, 2.0 * s_near, kTol);

  // Orthographic ignores distance and uses ortho_height
  cam.orthographic = true;
  cam.ortho_height = 5.0;
  const double s_ortho = TransformGizmoCore::computeWorldScale({0.0, 0.0, 0.0}, cam, 1.5);
  EXPECT_NEAR(s_ortho, (120.0 / 600.0) * 5.0 * 1.5, kTol);
}

namespace
{
CameraState makeFrontCamera(const Vec3 & pos = {0.0, 0.0, 5.0})
{
  CameraState cam;
  cam.position = pos;
  cam.forward = {0.0, 0.0, -1.0};
  cam.right = {1.0, 0.0, 0.0};
  cam.up = {0.0, 1.0, 0.0};
  cam.orthographic = false;
  cam.fov_y_rad = M_PI / 2.0;  // scale at z=0 from z=5 is 2.0
  cam.viewport_height_px = 600.0;
  return cam;
}

Ray rayFromTo(const Vec3 & from, const Vec3 & target)
{
  return {from, (target - from).normalized()};
}
}  // namespace

TEST(TransformGizmoCoreTest, HitTestsTranslatePositiveAndNegativeAxesAndCones)
{
  TransformGizmoCore gizmo;
  // Use an oblique camera so X, Y, Z are all visible
  CameraState cam;
  cam.position = {4.0, 4.0, 4.0};
  cam.forward = (Vec3{0.0, 0.0, 0.0} - cam.position).normalized();
  cam.right = cam.forward.cross({0.0, 0.0, 1.0}).normalized();
  cam.up = cam.right.cross(cam.forward).normalized();
  cam.fov_y_rad = M_PI / 3.0;
  cam.viewport_height_px = 600.0;

  const double scale = TransformGizmoCore::computeWorldScale({0.0, 0.0, 0.0}, cam, 1.0);

  auto hit_px = gizmo.hitTest(rayFromTo(cam.position, {0.6 * scale, 0.0, 0.0}), cam);
  EXPECT_EQ(hit_px.handle, GizmoHandle::TranslatePosX);

  auto hit_py = gizmo.hitTest(rayFromTo(cam.position, {0.0, 0.9 * scale, 0.0}), cam);
  EXPECT_EQ(hit_py.handle, GizmoHandle::TranslatePosY);

  auto hit_pz = gizmo.hitTest(rayFromTo(cam.position, {0.0, 0.0, 0.7 * scale}), cam);
  EXPECT_EQ(hit_pz.handle, GizmoHandle::TranslatePosZ);

  auto hit_nx = gizmo.hitTest(rayFromTo(cam.position, {-0.92 * scale, 0.0, 0.0}), cam);
  EXPECT_EQ(hit_nx.handle, GizmoHandle::TranslateNegX);

  auto hit_nz = gizmo.hitTest(rayFromTo(cam.position, {0.0, 0.0, -0.92 * scale}), cam);
  EXPECT_EQ(hit_nz.handle, GizmoHandle::TranslateNegZ);

  auto miss = gizmo.hitTest(rayFromTo(cam.position, {3.0 * scale, 3.0 * scale, 0.0}), cam);
  EXPECT_FALSE(miss.hit());
}

TEST(TransformGizmoCoreTest, HitTestsTranslatePlanesAndCenterScreenHandle)
{
  TransformGizmoCore gizmo;
  CameraState cam;
  cam.position = {4.0, 4.0, 4.0};
  cam.forward = (Vec3{0.0, 0.0, 0.0} - cam.position).normalized();
  cam.right = cam.forward.cross({0.0, 0.0, 1.0}).normalized();
  cam.up = cam.right.cross(cam.forward).normalized();
  cam.fov_y_rad = M_PI / 3.0;
  cam.viewport_height_px = 600.0;
  const double scale = TransformGizmoCore::computeWorldScale({0.0, 0.0, 0.0}, cam, 1.0);

  // Midpoint of plane squares is 0.40 * scale
  auto hit_xy = gizmo.hitTest(rayFromTo(cam.position, {0.40 * scale, 0.40 * scale, 0.0}), cam);
  EXPECT_EQ(hit_xy.handle, GizmoHandle::TranslatePlaneXY);

  auto hit_yz = gizmo.hitTest(rayFromTo(cam.position, {0.0, 0.40 * scale, 0.40 * scale}), cam);
  EXPECT_EQ(hit_yz.handle, GizmoHandle::TranslatePlaneYZ);

  auto hit_xz = gizmo.hitTest(rayFromTo(cam.position, {0.40 * scale, 0.0, 0.40 * scale}), cam);
  EXPECT_EQ(hit_xz.handle, GizmoHandle::TranslatePlaneXZ);

  auto hit_center = gizmo.hitTest(rayFromTo(cam.position, {0.0, 0.0, 0.0}), cam);
  EXPECT_EQ(hit_center.handle, GizmoHandle::TranslateScreen);
}

TEST(TransformGizmoCoreTest, HitTestsRotateRingsInRotateMode)
{
  TransformGizmoCore gizmo;
  GizmoConfig cfg = gizmo.config();
  cfg.mode = GizmoMode::Rotate;
  gizmo.setConfig(cfg);

  const CameraState cam = makeFrontCamera({0.0, 0.0, 5.0});
  const double scale = TransformGizmoCore::computeWorldScale({0.0, 0.0, 0.0}, cam, 1.0);

  // Ring Z lies in XY plane at radius 1.0 * scale; point (0.707, 0.707, 0) * scale is only on Z ring
  const double c45 = std::sqrt(0.5) * scale;
  auto hit_rz = gizmo.hitTest(rayFromTo(cam.position, {c45, c45, 0.0}), cam);
  EXPECT_EQ(hit_rz.handle, GizmoHandle::RotateZ);

  // Center should not hit in Rotate mode
  auto miss_center = gizmo.hitTest(rayFromTo(cam.position, {0.0, 0.0, 0.0}), cam);
  EXPECT_FALSE(miss_center.hit());
}

TEST(TransformGizmoCoreTest, MultiGizmoCloserInstanceHasSmallerHitDistance)
{
  TransformGizmoCore near_gizmo;
  near_gizmo.setPose({{0.0, 0.0, 2.0}, {}});
  TransformGizmoCore far_gizmo;
  far_gizmo.setPose({{0.0, 0.0, 0.0}, {}});

  const CameraState cam = makeFrontCamera({0.0, 0.0, 6.0});
  const Ray center_ray = rayFromTo(cam.position, {0.0, 0.0, 0.0});

  const auto hit_near = near_gizmo.hitTest(center_ray, cam);
  const auto hit_far = far_gizmo.hitTest(center_ray, cam);
  ASSERT_TRUE(hit_near.hit());
  ASSERT_TRUE(hit_far.hit());
  EXPECT_LT(hit_near.distance, hit_far.distance);
}

TEST(TransformGizmoCoreTest, DragsSingleAxisWithDefaultSnapAndShiftOverride)
{
  TransformGizmoCore gizmo;
  const CameraState cam = makeFrontCamera({0.0, 0.0, 5.0});

  ASSERT_TRUE(gizmo.beginDrag(
    GizmoHandle::TranslatePosX, rayFromTo(cam.position, {0.5, 0.0, 0.0}), cam));
  EXPECT_TRUE(gizmo.isDragging());

  // Move +0.23 m along X -> default snap (0.05 m) rounds to 0.25 m
  gizmo.updateDrag(rayFromTo(cam.position, {0.73, 0.0, 0.0}), /*shift_held=*/false);
  EXPECT_NEAR(gizmo.pose().position.x, 0.25, kTol);
  EXPECT_NEAR(gizmo.pose().position.y, 0.0, kTol);
  EXPECT_NEAR(gizmo.pose().position.z, 0.0, kTol);

  // Hold Shift -> disables snap, continuous exact 0.23 m
  gizmo.updateDrag(rayFromTo(cam.position, {0.73, 0.0, 0.0}), /*shift_held=*/true);
  EXPECT_NEAR(gizmo.pose().position.x, 0.23, kTol);

  const Pose committed = gizmo.endDrag();
  EXPECT_FALSE(gizmo.isDragging());
  EXPECT_NEAR(committed.position.x, 0.23, kTol);
}

TEST(TransformGizmoCoreTest, DragsDualAxisPlaneAndCenterScreenHandle)
{
  TransformGizmoCore gizmo;
  gizmo.setPose({{0.0, 0.0, 1.0}, {}});
  const CameraState cam = makeFrontCamera({0.0, 0.0, 6.0});

  // XY plane drag: Z must stay strictly 1.0
  ASSERT_TRUE(gizmo.beginDrag(
    GizmoHandle::TranslatePlaneXY, rayFromTo(cam.position, {0.4, 0.4, 1.0}), cam));
  gizmo.updateDrag(rayFromTo(cam.position, {0.9, 1.1, 1.0}), /*shift_held=*/true);
  EXPECT_NEAR(gizmo.pose().position.x, 0.5, kTol);
  EXPECT_NEAR(gizmo.pose().position.y, 0.7, kTol);
  EXPECT_NEAR(gizmo.pose().position.z, 1.0, kTol);
  gizmo.endDrag();

  // Center screen-plane drag: moves in camera right/up plane at gizmo depth
  ASSERT_TRUE(gizmo.beginDrag(
    GizmoHandle::TranslateScreen, rayFromTo(cam.position, {0.5, 0.7, 1.0}), cam));
  gizmo.updateDrag(rayFromTo(cam.position, {0.2, 0.3, 1.0}), /*shift_held=*/true);
  EXPECT_NEAR(gizmo.pose().position.x, 0.2, kTol);
  EXPECT_NEAR(gizmo.pose().position.y, 0.3, kTol);
  EXPECT_NEAR(gizmo.pose().position.z, 1.0, kTol);
  gizmo.endDrag();
}

TEST(TransformGizmoCoreTest, DragsRotateRingAndRespectsLocalVsWorldSpace)
{
  TransformGizmoCore gizmo;
  GizmoConfig cfg = gizmo.config();
  cfg.mode = GizmoMode::Rotate;
  gizmo.setConfig(cfg);
  const CameraState cam = makeFrontCamera({0.0, 0.0, 5.0});

  // Start on +X of Z ring, drag to +40 deg -> snaps to 45 deg by default
  const double rad40 = 40.0 * M_PI / 180.0;
  ASSERT_TRUE(gizmo.beginDrag(
    GizmoHandle::RotateZ, rayFromTo(cam.position, {1.0, 0.0, 0.0}), cam));
  gizmo.updateDrag(
    rayFromTo(cam.position, {std::cos(rad40), std::sin(rad40), 0.0}), /*shift_held=*/false);
  EXPECT_NEAR(TransformGizmoCore::quatToRpyDeg(gizmo.pose().orientation).yaw, 45.0, 1e-2);

  // Shift held -> continuous 40 deg
  gizmo.updateDrag(
    rayFromTo(cam.position, {std::cos(rad40), std::sin(rad40), 0.0}), /*shift_held=*/true);
  EXPECT_NEAR(TransformGizmoCore::quatToRpyDeg(gizmo.pose().orientation).yaw, 40.0, 1e-2);

  // Accumulate past +180 deg continuously without wrapping to -180 deg
  for (int deg : {100, 160, 210}) {
    const double rad = deg * M_PI / 180.0;
    gizmo.updateDrag(
      rayFromTo(cam.position, {std::cos(rad), std::sin(rad), 0.0}), /*shift_held=*/true);
  }
  EXPECT_NEAR(gizmo.feedback().rotation_angle_rad * (180.0 / M_PI), 210.0, 1e-2);
  gizmo.endDrag();

  // Local vs World translation when yaw = 90 deg
  gizmo.setPose({{0.0, 0.0, 0.0}, TransformGizmoCore::rpyDegToQuat({0.0, 0.0, 90.0})});
  cfg.mode = GizmoMode::Translate;
  cfg.space = GizmoSpace::Local;
  gizmo.setConfig(cfg);
  ASSERT_TRUE(gizmo.beginDrag(
    GizmoHandle::TranslatePosX, rayFromTo(cam.position, {0.0, 0.5, 0.0}), cam));
  gizmo.updateDrag(rayFromTo(cam.position, {0.0, 1.5, 0.0}), /*shift_held=*/true);
  EXPECT_NEAR(gizmo.pose().position.x, 0.0, kTol);
  EXPECT_NEAR(gizmo.pose().position.y, 1.0, kTol);
  gizmo.endDrag();

  cfg.space = GizmoSpace::World;
  gizmo.setConfig(cfg);
  gizmo.setPose({{0.0, 0.0, 0.0}, TransformGizmoCore::rpyDegToQuat({0.0, 0.0, 90.0})});
  ASSERT_TRUE(gizmo.beginDrag(
    GizmoHandle::TranslatePosX, rayFromTo(cam.position, {0.5, 0.0, 0.0}), cam));
  gizmo.updateDrag(rayFromTo(cam.position, {1.5, 0.0, 0.0}), /*shift_held=*/true);
  EXPECT_NEAR(gizmo.pose().position.x, 1.0, kTol);
  EXPECT_NEAR(gizmo.pose().position.y, 0.0, kTol);
  gizmo.endDrag();
}

TEST(TransformGizmoCoreTest, CancelDragRestoresPreDragPoseAndParallelRayIsSafe)
{
  TransformGizmoCore gizmo;
  GizmoConfig cfg = gizmo.config();
  cfg.space = GizmoSpace::World;
  gizmo.setConfig(cfg);
  const Pose initial{{1.0, 2.0, 3.0}, TransformGizmoCore::rpyDegToQuat({10.0, 20.0, 30.0})};
  gizmo.setPose(initial);
  const CameraState cam = makeFrontCamera({1.0, 2.0, 8.0});

  ASSERT_TRUE(gizmo.beginDrag(
    GizmoHandle::TranslatePlaneXY, rayFromTo(cam.position, {1.4, 2.4, 3.0}), cam));
  gizmo.updateDrag(rayFromTo(cam.position, {2.0, 3.0, 3.0}), /*shift_held=*/true);
  EXPECT_NEAR(gizmo.pose().position.x, 1.6, kTol);

  // Parallel ray to XY plane should not corrupt pose with NaN
  const Ray parallel_ray{{1.0, 2.0, 8.0}, {1.0, 0.0, 0.0}};
  gizmo.updateDrag(parallel_ray, /*shift_held=*/true);
  EXPECT_TRUE(std::isfinite(gizmo.pose().position.x));
  EXPECT_NEAR(gizmo.pose().position.x, 1.6, kTol);

  // Cancel restores exact initial pose
  const Pose restored = gizmo.cancelDrag();
  EXPECT_FALSE(gizmo.isDragging());
  EXPECT_NEAR(restored.position.x, initial.position.x, kTol);
  EXPECT_NEAR(restored.position.y, initial.position.y, kTol);
  EXPECT_NEAR(restored.position.z, initial.position.z, kTol);
}
