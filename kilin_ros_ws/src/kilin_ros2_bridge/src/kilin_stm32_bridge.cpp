#include "kilin_ros2_bridge/conversion.hpp"

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <exception>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <mutex>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"

namespace
{
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using v15::MotorCmd;
using v15::MotorState;
using v15::PowerCmd;
using v15::PowerState;

// Wait for CM4 to consume a REST command before changing an active hub's mode.
struct HubTransition {
  uint8_t active_mode = v15::rest;
  bool waiting = false;
  uint32_t first_rest = 0;

  void request(uint8_t desired_mode, uint32_t sequence)
  {
    if (!waiting && active_mode != v15::rest && active_mode != desired_mode) {
      first_rest = sequence;
      waiting = true;
    }
  }

  void observe(const v15::Motor<int32_t> &hub, uint32_t used)
  {
    if (waiting && (used == first_rest || v15::newer(used, first_rest)) &&
        (hub.flags & v15::ready) && !(hub.flags & (v15::enabled | v15::rest_pending)) &&
        (hub.mode == v15::rest || hub.mode == v15::unavailable)) {
      waiting = false;
      active_mode = v15::rest;
    }
  }
};

sockaddr_in endpoint(const std::string &ip, int port)
{
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_port = htons(port);
  if (inet_pton(AF_INET, ip.c_str(), &address.sin_addr) != 1) {
    throw std::invalid_argument("Invalid IPv4 address: " + ip);
  }
  return address;
}

class Stm32Bridge : public rclcpp::Node
{
public:
  Stm32Bridge() : Node("kilin_stm32_bridge")
  {
    const auto host = declare_parameter<std::string>("stm32_ip", "192.168.0.154");
    const auto port = declare_parameter<int>("stm32_port", 46001);
    const auto local = declare_parameter<std::string>("local_ip", "0.0.0.0");
    const auto rate = declare_parameter<int>("communication_hz", 1000);
    const auto sync = declare_parameter<int>("time_sync_hz", 1);
    const auto timeout = declare_parameter<int>("feedback_timeout_ms", 100);
    hub_kt_ = declare_parameter<double>("hub_kt", 0.375);
    if (!std::isfinite(hub_kt_) || hub_kt_ <= 0) {
      throw std::invalid_argument("hub_kt must be finite and positive");
    }
    const auto names = declare_parameter<std::vector<std::string>>(
      "module_order", {"A", "B", "C", "D"});
    auto sorted = names;
    std::sort(sorted.begin(), sorted.end());
    if (sorted != std::vector<std::string>{"A", "B", "C", "D"}) {
      throw std::invalid_argument("module_order must be a permutation of A, B, C, D");
    }
    for (size_t i = 0; i < order_.size(); ++i) order_[i] = names[i][0] - 'A';
    if (port < 1 || port > 65535 || rate < 1 || rate > 1000 ||
        sync < 1 || sync > rate || timeout <= 0) {
      throw std::invalid_argument("Invalid UDP port, communication rate, sync rate or timeout");
    }
    peer_ = endpoint(host, port);
    local_ = endpoint(local, 0);
    period_ = 1000000000ns / rate;
    sync_period_ = 1000000000ns / sync;
    timeout_ = std::chrono::milliseconds(timeout);
    motor_pub_ = create_publisher<MotorState>("motor/state", 10);
    power_pub_ = create_publisher<PowerState>("power/state", 10);
    motor_sub_ = create_subscription<MotorCmd>("motor/command", 10,
      [this](MotorCmd::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!connected_) return;
        try {
          desired_ = v15::encode(*msg, order_, hub_kt_);
        } catch (const std::invalid_argument &e) {
          desired_ = {};
          RCLCPP_WARN_THROTTLE(get_logger(), log_clock_, 2000,
            "Invalid command (%s), requesting REST for all motors", e.what());
        }
      });
    power_sub_ = create_subscription<PowerCmd>("power/command", 10,
      [this](PowerCmd::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!connected_) return;
        rails_ = v15::encodePower(*msg);
      });
    RCLCPP_INFO(get_logger(), "UDP v15 %s -> %s:%d at %d Hz, limb order %s%s%s%s",
      local.c_str(), host.c_str(), static_cast<int>(port), static_cast<int>(rate),
      names[0].c_str(), names[1].c_str(), names[2].c_str(), names[3].c_str());
  }

  ~Stm32Bridge() override
  {
    if (fd_ >= 0) ::close(fd_);
  }

  void run()
  {
    resetSession();
    auto release = Clock::now();
    while (rclcpp::ok()) {
      const auto current = Clock::now();
      if (current < release) {
        std::this_thread::sleep_until(release);
        continue;
      }
      if (connected_ && current - last_feedback_ >= timeout_) {
        RCLCPP_WARN(get_logger(), "Feedback timeout, clearing commands and reconnecting");
        resetSession();
        ::close(fd_);
        fd_ = -1;
      }
      if (fd_ < 0 && !openSocket()) {
        release = current + 250ms;
        continue;
      }
      const auto skipped = (current - release) / period_;
      skipped_slots_ += skipped;
      release += (skipped + 1) * period_;
      sendCommand(false);
      receivePending();
      if (connected_ && Clock::now() >= next_sync_) sendClock();
    }
  }

  void stop()
  {
    if (fd_ >= 0 && connected_) sendCommand(true);
  }

private:
  bool openSocket()
  {
    fd_ = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (fd_ < 0 ||
        ::bind(fd_, reinterpret_cast<const sockaddr *>(&local_), sizeof(local_)) < 0 ||
        ::connect(fd_, reinterpret_cast<const sockaddr *>(&peer_), sizeof(peer_)) < 0) {
      const int error = errno;
      if (fd_ >= 0) ::close(fd_);
      fd_ = -1;
      RCLCPP_WARN_THROTTLE(get_logger(), log_clock_, 2000,
        "Cannot open UDP socket: %s, retrying", std::strerror(error));
      return false;
    }
    return true;
  }

  void resetSession()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      connected_ = false;
      rails_ = 0;
      desired_ = {};
    }
    const uint32_t old = session_;
    do {
      session_ = random_();
    } while (session_ == 0 || session_ == old);
    tx_seq_ = rx_seq_ = tick_ = sync_seq_ = 0;
    sync_pending_ = false;
    next_sync_ = Clock::time_point{};
    motor_state_ = MotorState{};
    hubs_ = {};
    feedback_gaps_ = skipped_ticks_ = skipped_slots_ = 0;
    RCLCPP_INFO(get_logger(), "Connecting with REST and all rails off, session %u", session_);
  }

  bool sendPacket(const void *data, size_t size)
  {
    const ssize_t n = ::send(fd_, data, size, 0);
    if (n == static_cast<ssize_t>(size)) return true;
    const int error = errno;
    RCLCPP_WARN_THROTTLE(get_logger(), log_clock_, 2000, "UDP send: %s",
      n < 0 ? std::strerror(error) : "short datagram");
    return false;
  }

  void sendCommand(bool shutdown)
  {
    v15::Command cmd{v15::command_magic, session_, ++tx_seq_, 0, {}};
    if (!shutdown) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        cmd.rails = rails_;
        cmd.limbs = desired_;
      }
      bool pending = false;
      for (size_t i = 0; i < hubs_.size(); ++i) {
        hubs_[i].request(cmd.limbs[i].hub_mode, tx_seq_);
        pending |= hubs_[i].waiting;
      }
      // CM4 rejects re-arming while any motor still has a pending REST.
      for (size_t i = 0; i < hubs_.size(); ++i) {
        auto &limb = cmd.limbs[i];
        if (pending && (hubs_[i].waiting || hubs_[i].active_mode == v15::rest)) {
          limb.hub_mode = v15::rest;
          limb.hub_target = 0;
        } else {
          hubs_[i].active_mode = limb.hub_mode;
        }
      }
    }
    sendPacket(&cmd, sizeof(cmd));
  }

  void sendClock()
  {
    if (sync_pending_) {
      RCLCPP_WARN_THROTTLE(get_logger(), log_clock_, 5000, "No reply to UTC sync query");
    }
    const auto utc = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::system_clock::now().time_since_epoch());
    const v15::ClockQuery query{
      v15::sync_magic, session_, ++sync_seq_, 0, static_cast<uint64_t>(utc.count())};
    sync_pending_ = sendPacket(&query, sizeof(query));
    next_sync_ = Clock::now() + sync_period_;
  }

  void receivePending()
  {
    // The extra byte prevents an oversized datagram from looking like valid feedback.
    uint8_t data[sizeof(v15::Feedback) + 1];
    for (int i = 0; i < 32; ++i) {
      const ssize_t n = ::recv(fd_, data, sizeof(data), 0);
      if (n < 0) {
        const int error = errno;
        if (error == EAGAIN || error == EWOULDBLOCK) break;
        if (error == EINTR) continue;
        RCLCPP_WARN_THROTTLE(get_logger(), log_clock_, 2000, "UDP receive: %s",
          std::strerror(error));
        break;
      }
      if (n == sizeof(v15::Feedback)) {
        v15::Feedback fb;
        std::memcpy(&fb, data, sizeof(fb));
        if (fb.magic != v15::feedback_magic || fb.session != session_ ||
            (connected_ && !v15::newer(fb.sequence, rx_seq_))) continue;
        handleFeedback(fb);
      } else if (n == sizeof(v15::LogStatus)) {
        v15::LogStatus status;
        std::memcpy(&status, data, sizeof(status));
        if (!sync_pending_ || status.magic != v15::status_magic ||
            status.session != session_ || status.sequence != sync_seq_) continue;
        sync_pending_ = false;
        if (!status.clock_valid || status.result) {
          RCLCPP_WARN_THROTTLE(get_logger(), log_clock_, 5000,
            "UTC sync failed, clock_valid=%u result=%u", status.clock_valid, status.result);
        }
      } else {
        RCLCPP_WARN_THROTTLE(get_logger(), log_clock_, 5000,
          "Unexpected UDP payload length: %zd", n);
      }
    }
  }

  void handleFeedback(const v15::Feedback &fb)
  {
    const auto received_at = Clock::now();
    const auto stamp = now();
    if (!connected_) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        connected_ = true;
      }
      RCLCPP_INFO(get_logger(), "STM32 feedback established, session %u", session_);
    } else {
      const uint32_t delta = fb.sequence - rx_seq_;
      feedback_gaps_ += delta - 1U;
      if (v15::newer(fb.tick, tick_)) skipped_ticks_ += fb.tick - tick_ - 1U;
      if (delta > 1 || fb.tick - tick_ > 1 || fb.gaps != last_command_gaps_ ||
          fb.send_errors != last_send_errors_ || skipped_slots_ != last_skipped_slots_) {
        RCLCPP_WARN_THROTTLE(get_logger(), log_clock_, 5000,
          "Session totals: command gaps=%u, feedback gaps=%lu, missing ticks=%lu, "
          "host slots skipped=%lu, CM7 send errors=%u", fb.gaps,
          static_cast<unsigned long>(feedback_gaps_), static_cast<unsigned long>(skipped_ticks_),
          static_cast<unsigned long>(skipped_slots_), fb.send_errors);
      }
    }
    last_command_gaps_ = fb.gaps;
    last_send_errors_ = fb.send_errors;
    last_skipped_slots_ = skipped_slots_;
    last_feedback_ = received_at;
    rx_seq_ = fb.sequence;
    tick_ = fb.tick;

    for (size_t i = 0; i < hubs_.size(); ++i) {
      hubs_[i].observe(fb.limbs[i].hub, fb.used);
    }
    v15::decodeMotors(fb, order_, motor_state_);
    PowerState power;
    v15::decodePower(fb.power, power);
    // kilin_logger pairs by ROS sequence, independent of the UDP session.
    ros_seq_ = ros_seq_ == std::numeric_limits<int32_t>::max() ? 0 : ros_seq_ + 1;
    motor_state_.header.seq = ros_seq_;
    motor_state_.header.time = stamp;
    power.header = motor_state_.header;
    motor_pub_->publish(motor_state_);
    power_pub_->publish(power);
  }

  rclcpp::Subscription<MotorCmd>::SharedPtr motor_sub_;
  rclcpp::Subscription<PowerCmd>::SharedPtr power_sub_;
  rclcpp::Publisher<MotorState>::SharedPtr motor_pub_;
  rclcpp::Publisher<PowerState>::SharedPtr power_pub_;
  v15::Order order_{};
  double hub_kt_;
  sockaddr_in peer_{}, local_{};
  Clock::duration period_{}, sync_period_{}, timeout_{};
  rclcpp::Clock log_clock_{RCL_STEADY_TIME};

  // Only the UDP thread writes connected_. ROS callbacks read it under the lock.
  std::mutex mutex_;
  bool connected_ = false;
  v15::Limbs desired_{};
  uint32_t rails_ = 0;

  int fd_ = -1;
  std::mt19937 random_{std::random_device{}()};
  uint32_t session_ = 0, tx_seq_ = 0, rx_seq_ = 0, tick_ = 0, sync_seq_ = 0;
  uint64_t feedback_gaps_ = 0, skipped_ticks_ = 0, skipped_slots_ = 0;
  uint32_t last_command_gaps_ = 0, last_send_errors_ = 0;
  uint64_t last_skipped_slots_ = 0;
  Clock::time_point last_feedback_{}, next_sync_{};
  bool sync_pending_ = false;
  std::array<HubTransition, 4> hubs_{};
  int32_t ros_seq_ = 0;
  MotorState motor_state_;
};
}  // namespace

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<Stm32Bridge>();
    std::exception_ptr worker_error;
    std::thread udp([&node, &worker_error] {
      try {
        node->run();
      } catch (...) {
        worker_error = std::current_exception();
        rclcpp::shutdown();
      }
      node->stop();
    });
    try {
      rclcpp::spin(node);
    } catch (...) {
      rclcpp::shutdown();
      udp.join();
      throw;
    }
    rclcpp::shutdown();
    udp.join();
    if (worker_error) std::rethrow_exception(worker_error);
  } catch (const std::exception &e) {
    RCLCPP_FATAL(rclcpp::get_logger("kilin_stm32_bridge"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  return 0;
}
