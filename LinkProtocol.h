#pragma once
// F767 <-> F446 (CAN1, 標準ID, ビッグエンディアン)。Mbed非依存。
#include <cstdint>

namespace link {
constexpr int CAN1_BAUD = 500000;
constexpr uint32_t ID_WHEELS = 0x100;  // F767->F446: count x3 (下位16bitの累積値), seq, 0
constexpr uint32_t ID_RESET  = 0x101;  // F767->F446: x[mm], y[mm], yaw[mrad], 0xA5, 0
constexpr uint32_t ID_POSE   = 0x200;  // F446->F767: x[mm], y[mm], yaw[mrad], flags, seq
constexpr uint32_t ID_VEL    = 0x201;  // F446->F767: vx[mm/s], vy[mm/s], wz[mrad/s], flags, seq (機体座標)
constexpr uint32_t ID_ZONE   = 0x202;  // F446->F767: zone, team, 壁距離[mm], 障害物距離[mm], status, seq
constexpr uint8_t RESET_MAGIC = 0xA5;

enum Flag : uint8_t {
    IMU_OK = 1,         // 0ならyawは駆動輪から推定
    WHEELS_OK = 2,      // 駆動輪カウントを受信中
    SLIP = 4,           // 中央エンコーダと駆動輪/IMUが食い違う
    ORIGIN_SET = 8,     // 起動後に原点リセットを受けた
    CALIBRATED = 16,    // F446の寸法設定が確認済み
    OUT_OF_FIELD = 32   // 推定位置がフィールド外 (オドメトリのずれ)
};

enum ZoneStatus : uint8_t {
    NEAR_WALL = 1,      // 壁までの距離 < ロボット半径
    NEAR_OBSTACLE = 2,  // 障害物までの距離 < ロボット半径
    ON_OBSTACLE = 4     // 中心が障害物の内側 (位置推定が誤り)
};

inline void put16(uint8_t* d, int32_t v)
{
    if (v > 32767) v = 32767;
    if (v < -32768) v = -32768;
    const uint16_t u = static_cast<uint16_t>(v);
    d[0] = static_cast<uint8_t>(u >> 8);
    d[1] = static_cast<uint8_t>(u);
}
inline int16_t get16(const uint8_t* d) { return static_cast<int16_t>((d[0] << 8) | d[1]); }
// 16bitの累積値は折り返すので、差は必ずこの関数で求める
inline void putCount(uint8_t* d, int64_t c)
{
    const uint16_t u = static_cast<uint16_t>(static_cast<uint64_t>(c));
    d[0] = static_cast<uint8_t>(u >> 8);
    d[1] = static_cast<uint8_t>(u);
}
inline int16_t countDiff(int16_t now, int16_t prev)
{
    return static_cast<int16_t>(static_cast<uint16_t>(now) - static_cast<uint16_t>(prev));
}
}  // namespace link
