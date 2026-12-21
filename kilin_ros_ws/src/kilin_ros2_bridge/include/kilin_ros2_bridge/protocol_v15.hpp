#pragma once

#include <array>
#include <cstdint>
#include <type_traits>

// Kilin_LLC_nucleoH755, Common/Inc/live_motor_protocol.h (8d3711d).
namespace v15
{
#if !defined(__BYTE_ORDER__) || __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error "Kilin Ethernet v15 requires a little-endian host"
#endif

constexpr uint32_t command_magic = 0x46434C4B;
constexpr uint32_t feedback_magic = 0x46464C4B;
constexpr uint32_t sync_magic = 0x31474C4B;
constexpr uint32_t status_magic = 0x31534C4B;
constexpr uint32_t rail_5v = 32, rail_12v = 1, rail_48v = 2;
constexpr uint16_t no_sample = 0xFFFF;

enum Mode : uint8_t {
  rest = 0, set_zero = 2, hall_calibrate = 3, position = 4,
  velocity = 5, torque = 6, brake = 7, unavailable = 255
};

enum Flags : uint8_t {
  enabled = 1, rest_pending = 2, ready = 4, velocity_valid = 16, effort_valid = 32
};

#pragma pack(push, 1)
struct LimbCommand {
  uint8_t hip_mode;
  float hip_position;
  uint16_t kp_centi, ki_milli, kd_milli;
  int16_t torque_mnm;
  uint8_t steer_mode;
  float steer_position;
  uint8_t hub_mode;
  union { int32_t hub_target; float hub_target_si; };
};

using Limbs = std::array<LimbCommand, 4>;

struct Command {
  uint32_t magic, session, sequence, rails;
  Limbs limbs;
};

template<typename Position>
struct Motor {
  uint8_t mode, flags;
  uint16_t age_ms;
  Position position;
  float velocity_rad_s, effort;
};

struct LimbFeedback {
  Motor<float> hip;
  float diff_rad;
  Motor<float> steer;
  Motor<int32_t> hub;  // Accumulated position in centidegrees.
};

struct Power {
  uint8_t rails, flags, trip, channels;
  uint16_t age_ms, errors;
  int16_t measurement[24];
};

struct Feedback {
  uint32_t magic, session, sequence, received, used, tick;
  uint64_t timestamp_us;
  uint32_t gaps, faults;
  uint8_t service_selector, service_status;
  uint16_t service_start_sequence;
  uint32_t send_errors;
  Power power;
  LimbFeedback limbs[4];
};

struct ClockQuery {
  uint32_t magic, session, sequence, action;
  uint64_t unix_ms;
};

struct LogStatus {
  uint32_t magic, session, sequence, state, result, count, capacity, clock_valid;
  uint32_t automatic, queued, dropped;
};
#pragma pack(pop)

static_assert(sizeof(LimbCommand) == 23 && sizeof(Command) == 108);
static_assert(sizeof(Motor<float>) == 16 && sizeof(LimbFeedback) == 52);
static_assert(sizeof(Power) == 56 && sizeof(Feedback) == 312);
static_assert(sizeof(ClockQuery) == 24 && sizeof(LogStatus) == 44);
static_assert(std::is_trivially_copyable_v<Feedback> && std::is_trivially_copyable_v<Command>);

inline bool newer(uint32_t sequence, uint32_t previous)
{
  const uint32_t delta = sequence - previous;
  return delta != 0 && delta < 0x80000000U;
}
}  // namespace v15
