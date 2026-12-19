#pragma once
// 両マイコンで共有する機体寸法。座標: +X=前(画像上側の車輪側), +Y=左, 反時計回りが正。
namespace cfg {
constexpr int WHEEL_COUNT = 3;                 // 順番は上、左下、右下
constexpr float WHEEL_RADIUS_M = 0.060f; // physical omni-wheel radius for drive kinematics
constexpr float ODOM_WHEEL_DIAMETER_M = 0.050f;
constexpr float ODOM_WHEEL_RADIUS_M = ODOM_WHEEL_DIAMETER_M * 0.5f;
// 旋回中心から各車輪中心まで [m]。順番は上、左下、右下。
constexpr float WHEEL_CENTER_RADIUS_M[WHEEL_COUNT] = {0.24440f, 0.26831f, 0.26831f};
// Rolling directions: front, rear-left, rear-right; +X=forward, +Y=left.
// These are wheel rolling axes, distinct from the wheel-center positions.
constexpr float WHEEL_ROLLING_DIRECTION_DEG[WHEEL_COUNT] = {90.0f, 225.0f, 315.0f};
}
