#include "frame_meta.h"

#include <cmath>
#include <cstring>
#include <initializer_list>

namespace {

// 3×3 行主序 double 小工具（仅本文件用）
void mat_mul(const double* a, const double* b, double* out) {
  double t[9];
  for (int r = 0; r < 3; r++) {
    for (int c = 0; c < 3; c++) {
      t[3 * r + c] = a[3 * r + 0] * b[0 + c] + a[3 * r + 1] * b[3 + c] + a[3 * r + 2] * b[6 + c];
    }
  }
  std::memcpy(out, t, sizeof t);
}

bool mat_inv(const double* m, double* out) {
  const double a = m[0], b = m[1], c = m[2];
  const double d = m[3], e = m[4], f = m[5];
  const double g = m[6], h = m[7], i = m[8];
  const double A = e * i - f * h, B = -(d * i - f * g), C = d * h - e * g;
  const double det = a * A + b * B + c * C;
  if (det == 0.0) return false;
  const double inv = 1.0 / det;
  out[0] = A * inv;
  out[1] = -(b * i - c * h) * inv;
  out[2] = (b * f - c * e) * inv;
  out[3] = B * inv;
  out[4] = (a * i - c * g) * inv;
  out[5] = -(a * f - c * d) * inv;
  out[6] = C * inv;
  out[7] = -(a * h - b * g) * inv;
  out[8] = (a * e - b * d) * inv;
  return true;
}

// transformations.py:141 euler2rot_single：Rz(yaw) @ Ry(pitch) @ Rx(roll)（Z-Y-X）
void rot_from_euler(const double euler[3], double* out) {
  const double phi = euler[0], theta = euler[1], psi = euler[2];  // roll, pitch, yaw
  const double cx = std::cos(phi), sx = std::sin(phi);
  const double cy = std::cos(theta), sy = std::sin(theta);
  const double cz = std::cos(psi), sz = std::sin(psi);
  const double rx[9] = {1, 0, 0, 0, cx, -sx, 0, sx, cx};
  const double ry[9] = {cy, 0, sy, 0, 1, 0, -sy, 0, cy};
  const double rz[9] = {cz, -sz, 0, sz, cz, 0, 0, 0, 1};
  double t[9];
  mat_mul(rz, ry, t);
  mat_mul(t, rx, out);
}

// camera.py:65-66 view_frame_from_device_frame = device_frame_from_view_frame.T
//（device x→forward,y→right,z→down；view x→right,y→down,z→forward）
const double kViewFromDevice[9] = {0, 1, 0,
                                   0, 0, 1,
                                   1, 0, 0};

// model.py:14-18 medmodel_intrinsics（MEDMODEL_CY = 47.6）
const double kMedmodelIntrinsics[9] = {910, 0, 256,
                                       0, 910, 47.6,
                                       0, 0, 1};

// model.py:36-40 sbigmodel_intrinsics（cy = 0.5 * (256 + 47.6) = 151.8）
const double kSbigmodelIntrinsics[9] = {455, 0, 256,
                                        0, 455, 151.8,
                                        0, 0, 1};

// ---- VEHICLE 编码（协议 v4）----
constexpr uint64_t kDeviceMotionMaxAgeNs = 100'000'000;  // 2 个 20 Hz FRAME
constexpr double kRadPerSToCentidegPerS = 180.0 * 100.0 / M_PI;  // rad/s → 0.01 °/s（右转/顺时针为正）

void mat_vec_transposed(const double m[9], const float v[3], double out[3]) {
  for (int r = 0; r < 3; r++) out[r] = m[r] * v[0] + m[3 + r] * v[1] + m[6 + r] * v[2];
}

// 非有限值 → 0；先取绝对值再换 cm/s，≥ 65535 饱和。
uint16_t m_per_s_to_cm_per_s(float m_per_s) {
  if (!std::isfinite(m_per_s)) return 0;
  const double cm_per_s = std::fabs(m_per_s) * 100.0;
  if (cm_per_s >= 65535.0) return 65535;
  return uint16_t(std::lround(cm_per_s));
}

// 非有限值 → INT16_MIN（无效哨兵）；结果钳在 ±32767，避开该哨兵。
int16_t rad_per_s_to_centideg_per_s(float rad_per_s) {
  if (!std::isfinite(rad_per_s)) return bgm1::kYawRateInvalidCentidegPerS;
  const double centideg_per_s = double(rad_per_s) * kRadPerSToCentidegPerS;
  if (centideg_per_s >= 32767.0) return 32767;
  if (centideg_per_s <= -32767.0) return -32767;
  return int16_t(std::lround(centideg_per_s));
}

}  // namespace

VehicleSample vehicle_sample_from_device_motion(const float rpy[3],
                                                const float velocity_device[3],
                                                const float angular_velocity_device[3],
                                                const DeviceMotionFlags& flags) {
  const double euler[3] = {rpy[0], rpy[1], rpy[2]};
  double device_from_calib[9];
  rot_from_euler(euler, device_from_calib);

  // calib_from_device = device_from_calib^T
  double v_body[3], w_body[3];
  mat_vec_transposed(device_from_calib, velocity_device, v_body);
  mat_vec_transposed(device_from_calib, angular_velocity_device, w_body);

  VehicleSample s;
  s.forward_speed_m_per_s = float(v_body[0]);
  s.lateral_speed_m_per_s = float(v_body[1]);
  // 车体系 FRD 的 z 轴向下：正 z 角速度 = 从上往下看顺时针 = 右转，与 bearing 同向。
  s.yaw_rate_rad_per_s = float(w_body[2]);
  const bool calib_ok = flags.calib_status != ExtrinsicsCalibStatus::kInvalid;
  s.yaw_source_ok = flags.event_valid && flags.sensors_ok && calib_ok && std::isfinite(s.yaw_rate_rad_per_s);
  s.speed_source_ok = flags.event_valid && flags.sensors_ok && flags.inputs_ok && flags.posenet_ok &&
                      calib_ok && std::isfinite(s.forward_speed_m_per_s);
  s.reversing = s.forward_speed_m_per_s < -0.3f;
  s.standstill = std::hypot(s.forward_speed_m_per_s, s.lateral_speed_m_per_s) < 0.1f;
  s.message_time_ns = flags.message_time_ns;
  return s;
}

const float kNarrowRoadIntrinsics[9] = {1141.5f, 0.f, 672.f,
                                        0.f, 1141.5f, 380.f,
                                        0.f, 0.f, 1.f};
const float kWideRoadIntrinsics[9] = {425.25f, 0.f, 672.f,
                                      0.f, 425.25f, 380.f,
                                      0.f, 0.f, 1.f};

void get_warp_matrix(const float rpy[3], const float intrinsics[9], bool bigmodel_frame, float out[9]) {
  const double euler[3] = {rpy[0], rpy[1], rpy[2]};
  double rot[9];
  rot_from_euler(euler, rot);

  double k_cam[9], k_model[9];
  for (int i = 0; i < 9; i++) {
    k_cam[i] = intrinsics[i];
    k_model[i] = bigmodel_frame ? kSbigmodelIntrinsics[i] : kMedmodelIntrinsics[i];
  }

  double tmp[9], camera_from_calib[9], calib_from_model[9], warp[9];
  mat_mul(k_cam, kViewFromDevice, tmp);
  mat_mul(tmp, rot, camera_from_calib);            // camera_from_calib = K_cam @ V @ R
  mat_mul(k_model, kViewFromDevice, tmp);
  if (!mat_inv(tmp, calib_from_model)) {           // calib_from_model = inv(K_model @ V)
    for (int i = 0; i < 9; i++) out[i] = 0.f;
    return;
  }
  mat_mul(camera_from_calib, calib_from_model, warp);

  for (int i = 0; i < 9; i++) out[i] = (float)warp[i];
}

bool camera_intrinsics(CameraModel sensor, bool wide, int width, int height, float out[9]) {
  std::memset(out, 0, 9 * sizeof(float));
  if (sensor == CameraModel::OS04C10 && width == 1344 && height == 760) {
    std::memcpy(out, wide ? kWideRoadIntrinsics : kNarrowRoadIntrinsics, 9 * sizeof(float));
    return true;
  }
  if (sensor != CameraModel::AR_OX || !((width == 1928 && height == 1208) || (width == 1344 && height == 760))) return false;
  // Full-frame IFE resize changes fx and fy independently; retain the AR/OX lens focal length.
  const double focal = wide ? 567.0 : 2648.0;
  out[0] = focal * width / 1928.0;
  out[4] = focal * height / 1208.0;
  out[2] = width * 0.5f;
  out[5] = height * 0.5f;
  out[8] = 1.f;
  return true;
}

MetaProvider::MetaProvider() {
  std::memcpy(intrinsics_road_, kNarrowRoadIntrinsics, sizeof intrinsics_road_);
  std::memcpy(intrinsics_wide_, kWideRoadIntrinsics, sizeof intrinsics_wide_);
  recompute_locked();
}

bool MetaProvider::set_camera_geometry(bool wide, CameraModel sensor, int width, int height) {
  float intrinsics[9];
  const bool valid = camera_intrinsics(sensor, wide, width, height, intrinsics);
  std::lock_guard<std::mutex> lk(mtx_);
  float* current = wide ? intrinsics_wide_ : intrinsics_road_;
  if (std::memcmp(current, intrinsics, sizeof intrinsics)) {
    std::memcpy(current, intrinsics, sizeof intrinsics);
    recompute_locked();
  }
  return valid;
}

void MetaProvider::warp(bool wide, float out[9]) const {
  std::lock_guard<std::mutex> lk(mtx_);
  std::memcpy(out, wide ? warp_wide_ : warp_road_, sizeof warp_road_);
}

void MetaProvider::recompute_locked() {
  get_warp_matrix(rpy_, intrinsics_road_, false, warp_road_);
  get_warp_matrix(rpy_, intrinsics_wide_, true, warp_wide_);
  for (bool wide : {false, true}) {
    const float* k = wide ? intrinsics_wide_ : intrinsics_road_;
    float* warp = wide ? warp_wide_ : warp_road_;
    const float shear = camera_offset_ / camera_height_;
    const float translation = -camera_offset_ / camera_height_ * (k[5] - k[4] * std::tan(rpy_[1]));
    for (int i = 0; i < 3; ++i) warp[i] += shear * warp[i+3] + translation * warp[i+6];
  }
}

void MetaProvider::set_rpy(const float rpy[3], float height, float offset) {
  std::lock_guard<std::mutex> lk(mtx_);
  rpy_[0] = rpy[0];
  rpy_[1] = rpy[1];
  rpy_[2] = rpy[2];
  camera_height_ = (std::isfinite(height) && height > 0.f) ? height : 1.22f;  // recompute 里作除数
  camera_offset_ = 0.9 * camera_offset_ + 0.1 * offset;
  recompute_locked();
}

void MetaProvider::set_model_inputs(const float action_t[2], uint8_t desire_class) {
  std::lock_guard<std::mutex> lk(mtx_);
  action_t_[0] = action_t[0];
  action_t_[1] = action_t[1];
  desire_class_ = desire_class;
}

void MetaProvider::reset_desire_latch() {
  std::lock_guard<std::mutex> lk(mtx_);
  prev_desire_class_ = 0;
  left_stop_since_ = last_left_stop_frame_ = 0;
  left_restart_sent_ = false;
}

void MetaProvider::set_vehicle(const VehicleSample& s) {
  std::lock_guard<std::mutex> lk(mtx_);
  vehicle_ = s;
}

void MetaProvider::fill(uint64_t t_eof, bgm1::FrameHeader* out) const {
  std::lock_guard<std::mutex> lk(mtx_);
  out->t_eof = t_eof;
  // VEHICLE：deviceMotion 在 t_eof+100 ms 窗口内（比 t_eof 新也算）；speed 与 yaw 各自判有效。
  out->vehicle = bgm1::Vehicle{};
  const VehicleSample& veh = vehicle_;
  const bool fresh = veh.message_time_ns != 0 && t_eof <= veh.message_time_ns + kDeviceMotionMaxAgeNs;
  uint8_t flags = 0;
  if (fresh && veh.speed_source_ok && std::isfinite(veh.forward_speed_m_per_s)) {
    flags |= bgm1::kVehicleSpeedValid;
    out->vehicle.speed_cm_per_s = m_per_s_to_cm_per_s(veh.forward_speed_m_per_s);
    if (veh.reversing) flags |= bgm1::kVehicleReverse;
    if (veh.standstill) flags |= bgm1::kVehicleStandstill;
  }
  if (fresh && veh.yaw_source_ok && std::isfinite(veh.yaw_rate_rad_per_s)) {
    out->vehicle.yaw_rate_centideg_per_s = rad_per_s_to_centideg_per_s(veh.yaw_rate_rad_per_s);
    if (out->vehicle.yaw_rate_centideg_per_s != bgm1::kYawRateInvalidCentidegPerS) flags |= bgm1::kVehicleYawValid;
  }
  out->vehicle.vehicle_state_flags = flags;
  // desire 电平 → pulse 边沿（MODEL_ABI §4.2）：d!=0 且换值才 one-hot 一次，通道 0 恒 0。
  // latch 每 fill 采样一次（fill=一帧模型执行输入，对齐上游 model.run() 内 prev_desire 语义）。
  for (int i = 0; i < 8; i++) out->desire[i] = 0.f;
  const uint8_t d = desire_class_;
  if (d != 0 && d != prev_desire_class_ && d < 8) out->desire[d] = 1.f;
  constexpr uint8_t turn_left = 1;
  constexpr uint64_t long_stop_ns = 20'000'000'000ULL;
  const bool continuous_stop = left_stop_since_ && t_eof > last_left_stop_frame_ &&
                               t_eof - last_left_stop_frame_ <= 100'000'000ULL;
  if (d != turn_left) left_restart_sent_ = false;
  if (d == turn_left && !left_restart_sent_ && out->vehicle.speed_valid() && !out->vehicle.reversing()) {
    if (out->vehicle.standstill()) {
      if (!continuous_stop) left_stop_since_ = t_eof;
      last_left_stop_frame_ = t_eof;
    } else {
      if (continuous_stop && last_left_stop_frame_ - left_stop_since_ >= long_stop_ns &&
          out->vehicle.speed_cm_per_s >= 10) {
        out->desire[turn_left] = 1.f;
        left_restart_sent_ = true;
      }
      left_stop_since_ = 0;
    }
  } else {
    left_stop_since_ = 0;
  }
  prev_desire_class_ = d;
  out->traffic_convention[0] = 1.f;                           // lean modeld is_rhd=False → [1, 0]
  out->traffic_convention[1] = 0.f;
  out->action_t[0] = action_t_[0];
  out->action_t[1] = action_t_[1];
  std::memcpy(out->warp_road, warp_road_, sizeof warp_road_);
  std::memcpy(out->warp_wide, warp_wide_, sizeof warp_wide_);
}
