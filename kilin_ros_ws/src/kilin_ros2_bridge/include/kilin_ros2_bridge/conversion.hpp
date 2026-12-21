#pragma once

#include <cmath>
#include <limits>
#include <stdexcept>

#include "kilin_ros2_bridge/protocol_v15.hpp"
#include "kilin_msgs/msg/motor_cmd_stamped.hpp"
#include "kilin_msgs/msg/motor_state_stamped.hpp"
#include "kilin_msgs/msg/power_cmd_stamped.hpp"
#include "kilin_msgs/msg/power_state_stamped.hpp"

namespace v15
{
using MotorCmd = kilin_msgs::msg::MotorCmdStamped;
using MotorState = kilin_msgs::msg::MotorStateStamped;
using PowerCmd = kilin_msgs::msg::PowerCmdStamped;
using PowerState = kilin_msgs::msg::PowerStateStamped;
using Order = std::array<size_t, 4>;
constexpr double cdeg_per_rad = 18000.0 / M_PI;

template<typename T>
T checked(double value, const char *field)
{
  const double rounded = std::round(value);
  if (!std::isfinite(rounded) || rounded < std::numeric_limits<T>::lowest() ||
      rounded > std::numeric_limits<T>::max()) {
    throw std::invalid_argument(field);
  }
  return static_cast<T>(rounded);
}

inline float checkedFloat(double value, const char *field)
{
  if (!std::isfinite(value) || std::abs(value) > std::numeric_limits<float>::max()) {
    throw std::invalid_argument(field);
  }
  return static_cast<float>(value);
}

inline float hubVelocityRadPerSec(double erpm)
{
  constexpr double pole_pairs = 10.0;
  return checkedFloat(erpm * (2.0 * M_PI / (60.0 * pole_pairs)), "hub velocity");
}

inline Limbs encode(const MotorCmd &msg, const Order &order, double hub_kt)
{
  const kilin_msgs::msg::LegCmd *modules[] = {
    &msg.module_a, &msg.module_b, &msg.module_c, &msg.module_d};
  Limbs limbs{};
  unsigned services = 0;
  bool running = false;
  for (size_t i = 0; i < limbs.size(); ++i) {
    const auto &leg = *modules[order[i]];
    const auto &hip = leg.hip;
    const auto &steer = leg.steering;
    const auto &hub = leg.hub;
    auto &out = limbs[i];
    const int hip_mode = hip.motor_mode == torque ? position : hip.motor_mode;
    for (int mode : {hip_mode, steer.motor_mode}) {
      switch (mode) {
        case rest: break;
        case set_zero:
        case hall_calibrate: ++services; break;
        case position: running = true; break;
        default: throw std::invalid_argument("unsupported hip or steering mode");
      }
    }
    out.hip_mode = hip_mode;
    if (hip_mode == position) {
      out.hip_position = checkedFloat(hip.position, "hip position");
      if (hip.motor_mode != torque) {
        out.kp_centi = checked<uint16_t>(hip.kp * 100, "hip kp");
        out.ki_milli = checked<uint16_t>(hip.ki * 1000, "hip ki");
        out.kd_milli = checked<uint16_t>(hip.kd * 1000, "hip kd");
      }
      out.torque_mnm = checked<int16_t>(hip.torque * 1000, "hip torque");
    }
    out.steer_mode = steer.motor_mode;
    if (steer.motor_mode == position) {
      double angle = std::fmod(steer.position, 2 * M_PI);
      if (angle < 0) angle += 2 * M_PI;
      out.steer_position = checkedFloat(angle, "steering position");
    }
    switch (hub.motor_mode) {
      case rest: break;
      case position:
        out.hub_target = checked<int32_t>(hub.position * cdeg_per_rad, "hub position");
        break;
      case velocity:
        out.hub_target_si = hubVelocityRadPerSec(hub.velocity);
        break;
      case torque:
      case brake:
        out.hub_target_si = checkedFloat(hub.torque * hub_kt, "hub torque");
        if (hub.motor_mode == brake && out.hub_target_si < 0) out.hub_target_si = 0;
        break;
      default: throw std::invalid_argument("unsupported hub mode");
    }
    out.hub_mode = hub.motor_mode;
    running |= hub.motor_mode != rest;
  }
  if (services > 1 || (services && running)) {
    throw std::invalid_argument("zero/calibration requires one motor and all others in REST");
  }
  return limbs;
}

template<typename Position>
void decodeMotor(const Motor<Position> &in, kilin_msgs::msg::MotorState &out)
{
  if (in.mode != unavailable) out.motor_mode = in.mode;
  out.error_code = (in.flags & ready) ? 0 : 1;
  const bool sample = in.age_ms != no_sample;
  if constexpr (std::is_same_v<Position, int32_t>) {
    out.position = sample ? in.position / cdeg_per_rad : 0.0;
  } else {
    out.position = sample ? in.position : 0.0;
  }
  out.velocity = sample && (in.flags & velocity_valid) ?
    in.velocity_rad_s : 0.0;
  out.torque = sample && (in.flags & effort_valid) ? in.effort : 0.0;
}

inline void decodeMotors(const Feedback &fb, const Order &order, MotorState &state)
{
  kilin_msgs::msg::LegState *modules[] = {
    &state.module_a, &state.module_b,
    &state.module_c, &state.module_d};
  for (size_t i = 0; i < order.size(); ++i) {
    const auto &limb = fb.limbs[i];
    auto &out = *modules[order[i]];
    decodeMotor(limb.hip, out.hip);
    out.hip.position_diff = limb.hip.age_ms == no_sample ?
      0.0 : limb.diff_rad;
    decodeMotor(limb.steer, out.steering);
    decodeMotor(limb.hub, out.hub);
  }
}

inline uint32_t encodePower(const PowerCmd &msg)
{
  return (msg.digital ? rail_5v : 0U) | (msg.signal ? rail_12v : 0U) |
    (msg.power ? rail_48v : 0U);
}

inline void decodePower(const Power &in, PowerState &out)
{
  out.digital = in.rails & rail_5v;
  out.signal = in.rails & rail_12v;
  out.power = in.rails & rail_48v;
  out.clean = false;
  double *currents[] = {&out.i_0, &out.i_1, &out.i_2, &out.i_3, &out.i_4, &out.i_5,
    &out.i_6, &out.i_7, &out.i_8, &out.i_9, &out.i_10, &out.i_11};
  double *voltages[] = {&out.v_0, &out.v_1, &out.v_2, &out.v_3, &out.v_4, &out.v_5,
    &out.v_6, &out.v_7, &out.v_8, &out.v_9, &out.v_10, &out.v_11};
  for (unsigned i = 0; i < 12; ++i) {
    const bool valid = in.age_ms != no_sample && in.channels >= 2 * i + 2;
    *currents[i] = valid ? in.measurement[2 * i] / 100.0 : 0.0;
    *voltages[i] = valid ? in.measurement[2 * i + 1] / 100.0 : 0.0;
  }
}

}  // namespace v15
