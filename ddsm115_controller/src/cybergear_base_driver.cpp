#include <linux/can/error.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>

#include "ddsm115_controller/cybergear_protocol.hpp"
#include "ddsm115_controller/safety_lease.hpp"
#include "ddsm115_controller/wheel_odometry.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/u_int8.hpp"

namespace cybergear
{
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using WheelSpeeds = std::pair<double, double>;

class CanBus
{
public:
  explicit CanBus(const std::string & interface)
  {
    sockaddr_can address{};
    address.can_family = AF_CAN;
    address.can_ifindex = if_nametoindex(interface.c_str());
    if (address.can_ifindex == 0) {throw std::runtime_error("Unknown CAN interface: " + interface);}
    fd_ = socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW);
    if (fd_ < 0) {fail("open SocketCAN");}
    const can_err_mask_t errors = CAN_ERR_TX_TIMEOUT | CAN_ERR_BUSOFF | CAN_ERR_RESTARTED;
    if (setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_ERR_FILTER, &errors, sizeof(errors)) < 0 ||
      bind(fd_, reinterpret_cast<const sockaddr *>(&address), sizeof(address)) < 0)
    {
      const std::error_code error(errno, std::generic_category());
      close(fd_);
      throw std::system_error(error, "configure SocketCAN " + interface);
    }
  }

  ~CanBus() {close(fd_);}
  CanBus(const CanBus &) = delete;
  CanBus & operator=(const CanBus &) = delete;

  void send(const can_frame & frame)
  {
    if (write(fd_, &frame, sizeof(frame)) != sizeof(frame)) {fail("send SocketCAN frame");}
  }

  template<typename CheckFrame>
  void discard_pending(CheckFrame check_frame)
  {
    // Type 2 has no sequence counter. Drain old replies before sending a new request.
    for (int i = 0; i < 64; ++i) {
      const auto frame = read_frame();
      if (!frame) {return;}
      check_frame(*frame);
    }
    throw std::runtime_error("SocketCAN receive backlog");
  }

  can_frame receive(Clock::time_point deadline)
  {
    while (Clock::now() < deadline) {
      if (auto frame = read_frame()) {return *frame;}
      const auto wait = std::chrono::ceil<std::chrono::milliseconds>(deadline - Clock::now());
      pollfd descriptor{fd_, POLLIN, 0};
      const auto timeout_ms = std::max<std::chrono::milliseconds::rep>(0, wait.count());
      const int result = poll(&descriptor, 1, static_cast<int>(timeout_ms));
      if (result < 0 && errno != EINTR) {fail("wait for SocketCAN reply");}
      if (result > 0 && (descriptor.revents & (POLLERR | POLLHUP | POLLNVAL))) {
        throw std::runtime_error("SocketCAN interface unavailable");
      }
    }
    throw std::runtime_error("CyberGear response timeout");
  }

private:
  static void fail(const char * operation)
  {
    throw std::system_error(errno, std::generic_category(), operation);
  }

  std::optional<can_frame> read_frame()
  {
    can_frame frame{};
    const auto size = read(fd_, &frame, sizeof(frame));
    if (size < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
      return std::nullopt;
    }
    if (size < 0) {fail("read SocketCAN frame");}
    if (size != sizeof(frame) || (frame.can_id & CAN_ERR_FLAG)) {
      throw std::runtime_error("SocketCAN receive or bus error");
    }
    return frame;
  }

  int fd_;
};

class BaseDriver : public rclcpp::Node
{
public:
  BaseDriver()
  : Node("base_driver"), wheel_(*this, false)
  {
    const auto interface = declare_parameter("can_interface", std::string("can0"));
    const int host = declare_parameter("host_can_id", 0);
    const int left = declare_parameter("left_motor_id", -1);
    const int right = declare_parameter("right_motor_id", -1);
    const double max_speed = declare_parameter("max_speed_rad_s", 3.0);
    const double max_current = declare_parameter("current_limit_a", 2.0);
    allow_drive_ = declare_parameter("allow_drive", false);
    if (host < 0 || host > 127 || left < 1 || left > 127 || right < 1 || right > 127 ||
      left == right || left == host || right == host ||
      !(max_speed > 0.0 && max_speed <= max_velocity) ||
      !(max_current > 0.0 && max_current <= 23.0))
    {
      throw std::invalid_argument("Invalid CyberGear CAN IDs, speed limit or current limit");
    }
    host_ = host;
    ids_ = {static_cast<std::uint8_t>(left), static_cast<std::uint8_t>(right)};
    max_rpm_ = max_speed / radians_per_second_per_rpm;
    current_bits_ = float_bits(max_current);
    bus_ = std::make_unique<CanBus>(interface);

    state_ = create_publisher<std_msgs::msg::UInt8>("/base/state", 1);
    diagnostics_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 1);
    mode_ = create_subscription<std_msgs::msg::UInt8>(
      "/base_safety/mode", rclcpp::QoS(1).reliable(),
      [this](std_msgs::msg::UInt8::ConstSharedPtr msg) {
        const auto now = Clock::now();
        const auto previous = lease_.mode(now);
        const bool previous_valid = previous != 0 || lease_.brake_requested(now);
        lease_.receive(msg->data, now);
        const auto requested = lease_.mode(now);
        if (previous != 2 || requested != 2) {command_.reset();}
        // Preserve a FREE or fault transition even if another heartbeat arrives before update().
        if (enabled_ && (!previous_valid || requested == 1 ||
          (requested == 0 && !lease_.brake_requested(now))))
        {
          must_stop_ = true;
        }
      });
    velocity_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel_safe", rclcpp::QoS(1),
      [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {
        const auto now = Clock::now();
        if (!allow_drive_ || lease_.mode(now) != 2) {return;}
        const auto speeds = wheel_.limited_command(*msg, max_rpm_);
        if (!speeds) {
          lease_.trip();
          must_stop_ = true;
          command_.reset();
          return;
        }
        if (!command_ && (std::abs(msg->linear.x) > 1e-3 || std::abs(msg->angular.z) > 1e-3)) {
          return;
        }
        command_ = speeds;
        command_time_ = now;
      });
    timer_ = create_wall_timer(33ms, [this]() {update();});
  }

  ~BaseDriver() override {stop_both(true);}

private:
  template<typename MakeRequest, typename Decode>
  auto exchange(MakeRequest make_request, Decode decode)
  {
    using Reply = decltype(decode(can_frame{}, ids_[0]));
    std::array<Reply, 2> replies{};
    const auto check_fault = [this](const can_frame & frame) {
        for (const auto id : ids_) {
          if (reports_fault(frame, host_, id)) {
            throw std::runtime_error("CyberGear fault frame from motor " + std::to_string(id));
          }
        }
      };
    bus_->discard_pending(check_fault);
    for (std::size_t i = 0; i < ids_.size(); ++i) {
      bus_->send(make_request(i));
    }
    const auto deadline = Clock::now() + 15ms;
    while (!replies[0] || !replies[1]) {
      const auto frame = bus_->receive(deadline);
      check_fault(frame);
      for (std::size_t i = 0; i < ids_.size(); ++i) {
        if (!replies[i]) {replies[i] = decode(frame, ids_[i]);}
      }
    }
    return std::array{*replies[0], *replies[1]};
  }

  template<typename MakeRequest>
  std::array<Feedback, 2> request_feedback(MakeRequest make_request, std::uint8_t expected_mode)
  {
    return exchange(make_request, [this, expected_mode](const can_frame & frame, std::uint8_t id) {
        auto feedback = decode_feedback(frame, host_, id);
        if (feedback && (feedback->faults != 0 || feedback->mode != expected_mode)) {
          throw std::runtime_error(
                  "CyberGear motor " + std::to_string(id) + " mode " +
                  std::to_string(feedback->mode) + " faults " +
                  std::to_string(feedback->faults));
        }
        return feedback;
      });
  }

  void set_parameter(std::uint16_t index, std::uint32_t value)
  {
    request_feedback([this, index, value](std::size_t i) {
        return parameter(write_type, host_, ids_[i], index, value);
      }, reset_status);
    const auto readback = exchange([this, index](std::size_t i) {
        return parameter(read_type, host_, ids_[i], index);
      }, [this, index](const can_frame & frame, std::uint8_t id) {
        return decode_parameter(frame, host_, id, index);
      });
    if (readback[0] != value || readback[1] != value) {
      throw std::runtime_error("CyberGear parameter readback mismatch at " + std::to_string(index));
    }
  }

  std::array<Feedback, 2> set_speed(WheelSpeeds rpm)
  {
    return request_feedback([this, rpm](std::size_t i) {
        const auto speed = (i == 0 ? rpm.first : rpm.second) * radians_per_second_per_rpm;
        return parameter(write_type, host_, ids_[i], speed_reference, float_bits(speed));
      }, running_status);
  }

  void stop_both(bool report_failure) noexcept
  {
    for (const auto id : ids_) {
      try {
        bus_->send(command(stop_type, host_, id));
      } catch (const std::exception & error) {
        if (report_failure) {
          std::fprintf(stderr, "CyberGear stop ID %u: %s\n", unsigned{id}, error.what());
        }
      }
    }
  }

  void update()
  {
    const auto time = Clock::now();
    std::string status = allow_drive_ ? "OK" : "Commissioning: DRIVE disabled";
    std::array<Feedback, 2> feedback{};
    bool feedback_valid = false;
    try {
      auto requested = lease_.mode(time);
      if (requested == 2 && command_ && time - command_time_ > 500ms) {
        lease_.trip();
        requested = 0;
      }
      const bool drive = allow_drive_ && requested == 2;
      const bool brake = allow_drive_ && lease_.brake_requested(time);
      if (drive && command_ && !must_stop_) {
        if (!enabled_) {
          set_parameter(run_mode, speed_mode);
          set_parameter(current_limit, current_bits_);
          set_parameter(speed_reference, float_bits(0.0F));
          const auto ready_time = Clock::now();
          if (!rclcpp::ok() || lease_.mode(ready_time) != 2 || ready_time - command_time_ > 500ms) {
            throw std::runtime_error("CyberGear authorization expired during enable preparation");
          }
          feedback = request_feedback([this](std::size_t i) {
              return command(enable_type, host_, ids_[i]);
            }, running_status);
          enabled_ = true;
          // Discard any setpoint queued before both wheels acknowledged enable.
          command_ = WheelSpeeds{};
        } else {
          feedback = set_speed(*command_);
        }
        status = "DRIVE";
      } else if (enabled_ && !must_stop_ && (brake || drive)) {
        // BRAKE may retain a healthy, already enabled speed loop at zero.
        // A later DRIVE still needs a fresh zero command before accepting motion.
        if (!drive) {command_.reset();}
        feedback = set_speed({});
        status = brake ? "BRAKE: zero-speed regulation" : "DRIVE: waiting for zero command";
      } else {
        enabled_ = false;
        if (!drive || must_stop_) {command_.reset();}
        feedback = request_feedback([this](std::size_t i) {
            return command(stop_type, host_, ids_[i]);
          }, reset_status);
        must_stop_ = false;
        if (allow_drive_) {
          status = requested == 1 ? "FREE: torque off" : "Standby: torque off";
        }
      }
      feedback_valid = true;
    } catch (const std::exception & error) {
      const bool was_driving = enabled_ || command_.has_value();
      enabled_ = false;
      command_.reset();
      lease_.trip();
      must_stop_ = true;
      stop_both(was_driving);
      status = error.what();
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "%s", error.what());
    }

    const auto left = feedback[0].velocity / radians_per_second_per_rpm;
    const auto right = feedback[1].velocity / radians_per_second_per_rpm;
    const bool healthy = feedback_valid && allow_drive_;
    wheel_.update(left, right, feedback_valid, time);
    std_msgs::msg::UInt8 state;
    const bool stopped = std::abs(left) <= 1.0 && std::abs(right) <= 1.0;
    state.data = healthy ? (stopped ? 3 : 1) : 0;
    state_->publish(state);
    if (time - diagnostics_time_ >= 1s) {
      diagnostic_msgs::msg::DiagnosticArray array;
      array.header.stamp = now();
      diagnostic_msgs::msg::DiagnosticStatus entry;
      entry.name = "base/cybergear";
      entry.hardware_id = std::to_string(ids_[0]) + "," + std::to_string(ids_[1]);
      entry.level = healthy ? entry.OK : (status == "Commissioning: DRIVE disabled" ?
        entry.WARN : entry.ERROR);
      entry.message = status;
      if (feedback_valid) {
        for (std::size_t i = 0; i < feedback.size(); ++i) {
          const std::string prefix = i == 0 ? "left_" : "right_";
          for (const auto & measurement : {
              std::pair{"velocity_rad_s", feedback[i].velocity},
              std::pair{"torque_nm", feedback[i].torque},
              std::pair{"temperature_c", feedback[i].temperature}})
          {
            diagnostic_msgs::msg::KeyValue value;
            value.key = prefix + measurement.first;
            value.value = std::to_string(measurement.second);
            entry.values.push_back(value);
          }
        }
      }
      array.status.push_back(entry);
      diagnostics_->publish(array);
      diagnostics_time_ = time;
    }
  }

  ddsm115_controller::WheelOdometry wheel_;
  ddsm115_controller::SafetyLease lease_{0.3};
  std::unique_ptr<CanBus> bus_;
  std::uint8_t host_{};
  std::array<std::uint8_t, 2> ids_{};
  std::uint32_t current_bits_{};
  double max_rpm_{};
  bool allow_drive_{false};
  bool enabled_{false};
  bool must_stop_{true};
  std::optional<WheelSpeeds> command_;
  Clock::time_point command_time_{};
  Clock::time_point diagnostics_time_{};
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr state_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr mode_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr velocity_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace cybergear

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<cybergear::BaseDriver>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("base_driver"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
