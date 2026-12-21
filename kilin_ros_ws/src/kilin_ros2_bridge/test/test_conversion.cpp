#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>

#include "kilin_ros2_bridge/conversion.hpp"

namespace
{
constexpr v15::Order abcd{0, 1, 2, 3};
constexpr double kt = 0.375;

TEST(Protocol, WireLayout)
{
  EXPECT_EQ(sizeof(v15::Command), 108u);
  EXPECT_EQ(sizeof(v15::Feedback), 312u);
  EXPECT_EQ(offsetof(v15::Command, limbs), 16u);
  EXPECT_EQ(offsetof(v15::LimbCommand, hub_target_si), 19u);
  EXPECT_EQ(offsetof(v15::Feedback, power), 48u);
  EXPECT_EQ(offsetof(v15::Feedback, limbs), 104u);
  EXPECT_EQ(offsetof(v15::LimbFeedback, steer), 20u);
  EXPECT_EQ(offsetof(v15::LimbFeedback, hub), 36u);
  EXPECT_EQ(v15::sync_magic, 0x31474C4Bu);
  EXPECT_EQ(v15::status_magic, 0x31534C4Bu);
  EXPECT_EQ(sizeof(v15::ClockQuery), 24u);
  EXPECT_EQ(sizeof(v15::LogStatus), 44u);
}

TEST(Protocol, GoldenCommand)
{
  v15::MotorCmd msg;
  auto & a = msg.module_a;
  a.hip.motor_mode = 4;
  a.hip.position = -1.5;
  a.hip.kp = 2.5;
  a.hip.ki = 0.125;
  a.hip.kd = 0.5;
  a.hip.torque = -0.25;
  a.steering.motor_mode = 4;
  a.steering.position = -M_PI / 2;
  a.hub.motor_mode = 4;
  a.hub.position = -M_PI;
  msg.module_b.hub.motor_mode = 5;
  msg.module_b.hub.velocity = 600;
  msg.module_c.hub.motor_mode = 6;
  msg.module_c.hub.torque = -2;
  msg.module_d.hub.motor_mode = 7;
  msg.module_d.hub.torque = 1;
  v15::PowerCmd power;
  power.digital = power.power = true;
  const v15::Command cmd{v15::command_magic, 0x12345678, 9, v15::encodePower(power),
    v15::encode(msg, abcd, kt)};

  // Firmware v15 little-endian header and four 23-byte limbs, independent of C++ layout.
  const uint8_t expected[] = {
    0x4b, 0x4c, 0x43, 0x46, 0x78, 0x56, 0x34, 0x12, 0x09, 0x00, 0x00, 0x00,
    0x22, 0x00, 0x00, 0x00,
    0x04, 0x00, 0x00, 0xc0, 0xbf, 0xfa, 0x00, 0x7d, 0x00, 0xf4, 0x01, 0x06,
    0xff, 0x04, 0xe4, 0xcb, 0x96, 0x40, 0x04, 0xb0, 0xb9, 0xff, 0xff,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x05, 0xdb, 0x0f, 0xc9, 0x40,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x06, 0x00, 0x00, 0x40, 0xbf,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x07, 0x00, 0x00, 0xc0, 0x3e,
  };
  static_assert(sizeof(expected) == sizeof(cmd));
  uint8_t actual[sizeof(cmd)];
  std::memcpy(actual, &cmd, sizeof(cmd));
  for (size_t i = 0; i < sizeof(cmd); ++i) {
    EXPECT_EQ(actual[i], expected[i]) << "Command byte " << i;
  }
}

TEST(Protocol, GoldenFeedback)
{
  // Fixed wire offsets from live_motor_protocol.h, including signed Hub centidegrees.
  std::array<uint8_t, 312> bytes{};
  std::memcpy(bytes.data(), "KLFF", 4);
  bytes[48] = 0x21;
  bytes[51] = 2;
  bytes[56] = 0x83;
  bytes[57] = 0xff;
  bytes[58] = 0xb0;
  bytes[59] = 0x04;
  const uint8_t limb[] = {
    4, 0x34, 1, 0, 0, 0, 0x80, 0xbf, 0, 0, 0, 0x40, 0, 0, 0x80, 0x3e,
    0, 0, 0, 0xbf,
    4, 0x34, 2, 0, 0, 0, 0x40, 0x40, 0, 0, 0x80, 0xbf, 0, 0, 0, 0x3f,
    5, 0x34, 3, 0, 0xd8, 0xdc, 0xff, 0xff, 0, 0, 0, 0xc0, 0, 0, 0x40, 0xbf
  };
  std::memcpy(bytes.data() + 104 + 3 * 52, limb, sizeof(limb));
  v15::Feedback fb;
  std::memcpy(&fb, bytes.data(), sizeof(fb));
  EXPECT_EQ(fb.magic, v15::feedback_magic);
  v15::MotorState state;
  v15::decodeMotors(fb, abcd, state);
  const auto & d = state.module_d;
  EXPECT_DOUBLE_EQ(d.hip.position, -1);
  EXPECT_DOUBLE_EQ(d.hip.position_diff, -0.5);
  EXPECT_DOUBLE_EQ(d.hip.velocity, 2);
  EXPECT_DOUBLE_EQ(d.hip.torque, 0.25);
  EXPECT_DOUBLE_EQ(d.steering.position, 3);
  EXPECT_DOUBLE_EQ(d.steering.velocity, -1);
  EXPECT_DOUBLE_EQ(d.steering.torque, 0.5);
  EXPECT_EQ(d.hub.motor_mode, 5);
  EXPECT_NEAR(d.hub.position, -M_PI / 2, 1e-12);
  EXPECT_DOUBLE_EQ(d.hub.velocity, -2);
  EXPECT_DOUBLE_EQ(d.hub.torque, -0.75);
  v15::PowerState power;
  v15::decodePower(fb.power, power);
  EXPECT_DOUBLE_EQ(power.i_0, -1.25);
  EXPECT_DOUBLE_EQ(power.v_0, 12);
}

TEST(Protocol, SequenceOrdering)
{
  EXPECT_TRUE(v15::newer(2, 1));
  EXPECT_FALSE(v15::newer(1, 1));
  EXPECT_FALSE(v15::newer(1, 2));
  EXPECT_TRUE(v15::newer(0, UINT32_MAX));
  EXPECT_FALSE(v15::newer(UINT32_MAX, 0));
  EXPECT_TRUE(v15::newer(0x7fffffff, 0));
  EXPECT_FALSE(v15::newer(0x80000000, 0));
}

TEST(Hip, TorqueUsesPositionWithZeroGains)
{
  v15::MotorCmd msg;
  auto & hip = msg.module_a.hip;
  hip.motor_mode = 6;
  hip.position = -0.5;
  hip.kp = hip.ki = hip.kd = 1;
  hip.torque = -1.2346;
  const auto limb = v15::encode(msg, abcd, kt)[0];
  EXPECT_EQ(limb.hip_mode, 4);
  EXPECT_FLOAT_EQ(limb.hip_position, -0.5f);
  EXPECT_EQ(limb.kp_centi, 0);
  EXPECT_EQ(limb.ki_milli, 0);
  EXPECT_EQ(limb.kd_milli, 0);
  EXPECT_EQ(limb.torque_mnm, -1235);
}

struct AngleCase {double degrees; double radians;};
class Steering : public testing::TestWithParam<AngleCase> {};

TEST_P(Steering, NormalizeAbsolutePosition)
{
  v15::MotorCmd msg;
  msg.module_a.steering.motor_mode = 4;
  msg.module_a.steering.position = GetParam().degrees * M_PI / 180;
  const auto limb = v15::encode(msg, abcd, kt)[0];
  EXPECT_NEAR(limb.steer_position, GetParam().radians, 1e-6);
}

INSTANTIATE_TEST_SUITE_P(
  Degrees, Steering, testing::Values(
    AngleCase{0, 0}, AngleCase{90, M_PI / 2}, AngleCase{-90, 1.5 * M_PI},
    AngleCase{-180, M_PI}, AngleCase{360, 0}, AngleCase{-360, 0},
    AngleCase{450, M_PI / 2}, AngleCase{-810, 1.5 * M_PI}));

TEST(Hub, SignedMultiTurnPosition)
{
  v15::MotorCmd msg;
  msg.module_b.hub.motor_mode = 4;
  msg.module_b.hub.position = -4 * M_PI;
  const auto limbs = v15::encode(msg, abcd, kt);
  EXPECT_EQ(limbs[1].hub_target, -72000);
}

struct HubCase {int mode; double input; double expected;};
class HubTarget : public testing::TestWithParam<HubCase> {};

TEST_P(HubTarget, ConvertWithoutBenchLimits)
{
  v15::MotorCmd msg;
  auto & hub = msg.module_c.hub;
  const auto param = GetParam();
  hub.motor_mode = param.mode;
  if (param.mode == 5) {
    hub.velocity = param.input;
  } else {
    hub.torque = param.input;
  }
  const auto limb = v15::encode(msg, abcd, kt)[2];
  EXPECT_EQ(limb.hub_mode, param.mode);
  EXPECT_NEAR(limb.hub_target_si, param.expected, 1e-6);
}

INSTANTIATE_TEST_SUITE_P(
  Modes, HubTarget, testing::Values(
    HubCase{5, 0, 0}, HubCase{5, 600, 2 * M_PI}, HubCase{5, -300, -M_PI},
    HubCase{5, 12.5, M_PI / 24}, HubCase{6, -2, -0.75}, HubCase{6, 4, 1.5},
    HubCase{7, -1, 0}, HubCase{7, 2, 0.75}));

TEST(Hub, ConfigurableTorqueConstant)
{
  v15::MotorCmd msg;
  msg.module_d.hub.motor_mode = 6;
  msg.module_d.hub.torque = 3;
  const auto limb = v15::encode(msg, abcd, 0.5)[3];
  EXPECT_FLOAT_EQ(limb.hub_target_si, 1.5f);
}

TEST(Modules, CommandAndFeedbackOrder)
{
  v15::MotorCmd msg;
  msg.module_a.hip.motor_mode = msg.module_b.hip.motor_mode = 4;
  msg.module_c.hip.motor_mode = msg.module_d.hip.motor_mode = 4;
  msg.module_a.hip.position = 1;
  msg.module_b.hip.position = 2;
  msg.module_c.hip.position = 3;
  msg.module_d.hip.position = 4;
  const auto limbs = v15::encode(msg, abcd, kt);
  v15::Feedback fb{};
  for (int i = 0; i < 4; ++i) {
    EXPECT_FLOAT_EQ(limbs[i].hip_position, i + 1);
    fb.limbs[i].hip.position = i + 1;
  }
  v15::MotorState state;
  v15::decodeMotors(fb, abcd, state);
  EXPECT_DOUBLE_EQ(state.module_a.hip.position, 1);
  EXPECT_DOUBLE_EQ(state.module_b.hip.position, 2);
  EXPECT_DOUBLE_EQ(state.module_c.hip.position, 3);
  EXPECT_DOUBLE_EQ(state.module_d.hip.position, 4);
}

TEST(Feedback, RetainLastAvailableMode)
{
  v15::Feedback fb{};
  v15::MotorState state;
  auto & hub = fb.limbs[0].hub;
  hub.mode = 255;
  v15::decodeMotors(fb, abcd, state);
  EXPECT_EQ(state.module_a.hub.motor_mode, 0);
  hub.mode = 6;
  v15::decodeMotors(fb, abcd, state);
  hub.mode = 255;
  v15::decodeMotors(fb, abcd, state);
  EXPECT_EQ(state.module_a.hub.motor_mode, 6);
  EXPECT_EQ(state.module_b.hub.motor_mode, 0);
}

TEST(Feedback, IndependentValidityAndReadyFlags)
{
  v15::Motor<float> motor{4, 0x14, 0, 1, 2, 3};
  kilin_msgs::msg::MotorState state;
  v15::decodeMotor(motor, state);
  EXPECT_EQ(state.error_code, 0);
  EXPECT_DOUBLE_EQ(state.velocity, 2);
  EXPECT_DOUBLE_EQ(state.torque, 0);
  motor.flags = 0x20;
  v15::decodeMotor(motor, state);
  EXPECT_EQ(state.error_code, 1);
  EXPECT_DOUBLE_EQ(state.velocity, 0);
  EXPECT_DOUBLE_EQ(state.torque, 3);
}

TEST(Feedback, NoSampleClearsMeasurements)
{
  v15::Feedback fb{};
  fb.limbs[0].hip = {4, 0x34, 1, 1, 2, 3};
  fb.limbs[0].diff_rad = 0.5f;
  v15::MotorState state;
  v15::decodeMotors(fb, abcd, state);
  fb.limbs[0].hip.age_ms = 0xffff;
  v15::decodeMotors(fb, abcd, state);
  const auto & hip = state.module_a.hip;
  EXPECT_DOUBLE_EQ(hip.position, 0);
  EXPECT_DOUBLE_EQ(hip.position_diff, 0);
  EXPECT_DOUBLE_EQ(hip.velocity, 0);
  EXPECT_DOUBLE_EQ(hip.torque, 0);
}

class Rails : public testing::TestWithParam<int> {};

TEST_P(Rails, CommandAndFeedback)
{
  const int bits = GetParam();
  v15::PowerCmd cmd;
  cmd.digital = bits & 0x20;
  cmd.signal = bits & 1;
  cmd.power = bits & 2;
  cmd.clean = cmd.trigger = cmd.steering_cali = true;
  EXPECT_EQ(v15::encodePower(cmd), static_cast<uint32_t>(bits));
  v15::Power power{};
  power.rails = bits;
  v15::PowerState state;
  v15::decodePower(power, state);
  EXPECT_EQ(state.digital, cmd.digital);
  EXPECT_EQ(state.signal, cmd.signal);
  EXPECT_EQ(state.power, cmd.power);
  EXPECT_FALSE(state.clean);
}

INSTANTIATE_TEST_SUITE_P(All, Rails, testing::Values(0, 1, 2, 3, 32, 33, 34, 35));

TEST(Power, AllCurrentAndVoltagePairs)
{
  v15::Power power{};
  power.channels = 24;
  for (int i = 0; i < 12; ++i) {
    power.measurement[2 * i] = -125 - 100 * i;
    power.measurement[2 * i + 1] = 1250 + 100 * i;
  }
  v15::PowerState s;
  v15::decodePower(power, s);
  const double currents[] = {
    s.i_0, s.i_1, s.i_2, s.i_3, s.i_4, s.i_5, s.i_6, s.i_7, s.i_8, s.i_9, s.i_10, s.i_11};
  const double voltages[] = {
    s.v_0, s.v_1, s.v_2, s.v_3, s.v_4, s.v_5, s.v_6, s.v_7, s.v_8, s.v_9, s.v_10, s.v_11};
  for (int i = 0; i < 12; ++i) {
    EXPECT_DOUBLE_EQ(currents[i], -1.25 - i) << i;
    EXPECT_DOUBLE_EQ(voltages[i], 12.5 + i) << i;
  }
}

TEST(Power, IncompletePairAndMissingSample)
{
  v15::Power power{};
  power.channels = 3;
  power.measurement[0] = power.measurement[2] = 150;
  power.measurement[1] = power.measurement[3] = 250;
  v15::PowerState s;
  v15::decodePower(power, s);
  EXPECT_DOUBLE_EQ(s.i_0, 1.5);
  EXPECT_DOUBLE_EQ(s.v_0, 2.5);
  EXPECT_DOUBLE_EQ(s.i_1, 0);
  EXPECT_DOUBLE_EQ(s.v_1, 0);
  power.age_ms = 0xffff;
  v15::decodePower(power, s);
  EXPECT_DOUBLE_EQ(s.i_0, 0);
  EXPECT_DOUBLE_EQ(s.v_0, 0);
}

TEST(Calibration, HipAndSteeringModesUntilManualRest)
{
  for (int mode : {2, 3}) {
    v15::MotorCmd msg;
    msg.module_a.hip.motor_mode = mode;
    auto limbs = v15::encode(msg, abcd, kt);
    EXPECT_EQ(limbs[0].hip_mode, mode);
    msg.module_a.hip.motor_mode = 0;
    msg.module_b.steering.motor_mode = mode;
    limbs = v15::encode(msg, abcd, kt);
    EXPECT_EQ(limbs[0].hip_mode, 0);
    EXPECT_EQ(limbs[1].steer_mode, mode);
  }
}

TEST(Calibration, RejectConcurrentRequestsAndMotion)
{
  v15::MotorCmd msg;
  msg.module_a.hip.motor_mode = 2;
  msg.module_d.steering.motor_mode = 3;
  EXPECT_THROW(v15::encode(msg, abcd, kt), std::invalid_argument);
  msg.module_d.steering.motor_mode = 0;
  msg.module_c.hub.motor_mode = 5;
  EXPECT_THROW(v15::encode(msg, abcd, kt), std::invalid_argument);
}

TEST(InvalidCommand, UnsupportedModes)
{
  v15::MotorCmd msg;
  msg.module_a.hip.motor_mode = 5;
  EXPECT_THROW(v15::encode(msg, abcd, kt), std::invalid_argument);
  msg.module_a.hip.motor_mode = 0;
  msg.module_b.steering.motor_mode = 6;
  EXPECT_THROW(v15::encode(msg, abcd, kt), std::invalid_argument);
  msg.module_b.steering.motor_mode = 0;
  for (int mode : {-1, 1, 2, 3, 255, 260}) {
    msg.module_c.hub.motor_mode = mode;
    EXPECT_THROW(v15::encode(msg, abcd, kt), std::invalid_argument);
  }
}

class InvalidValue : public testing::TestWithParam<double> {};

TEST_P(InvalidValue, RejectNonFiniteAndOverflow)
{
  v15::MotorCmd msg;
  msg.module_a.hub.motor_mode = 5;
  msg.module_a.hub.velocity = GetParam();
  EXPECT_THROW(v15::encode(msg, abcd, kt), std::invalid_argument);
  msg.module_a.hub.motor_mode = 4;
  msg.module_a.hub.position = GetParam();
  EXPECT_THROW(v15::encode(msg, abcd, kt), std::invalid_argument);
}

INSTANTIATE_TEST_SUITE_P(
  Numeric, InvalidValue, testing::Values(
    std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(),
    -std::numeric_limits<double>::infinity(), std::numeric_limits<double>::max()));

TEST(InvalidCommand, RejectGainAndTorqueOverflow)
{
  v15::MotorCmd msg;
  auto & hip = msg.module_a.hip;
  hip.motor_mode = 4;
  hip.kp = -1;
  EXPECT_THROW(v15::encode(msg, abcd, kt), std::invalid_argument);
  hip.kp = 655.36;
  EXPECT_THROW(v15::encode(msg, abcd, kt), std::invalid_argument);
  hip.kp = 0;
  hip.torque = 32.768;
  EXPECT_THROW(v15::encode(msg, abcd, kt), std::invalid_argument);
}
}  // namespace
