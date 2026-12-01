// Based on openarm_ros2/openarm_hardware's direct OpenArm CAN integration.
// Copyright 2025 Enactic, Inc. Local commissioning changes 2026.
// Licensed under the Apache License, Version 2.0.
// http://www.apache.org/licenses/LICENSE-2.0
// Distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <memory>
#include <net/if.h>
#include <poll.h>
#include <stdexcept>
#include <string>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <vector>

#include <openarm/can/socket/openarm.hpp>
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "motion_guard.hpp"

namespace openarm_left_commission {
using Callback = hardware_interface::CallbackReturn;
using Result = hardware_interface::return_type;
using Clock = std::chrono::steady_clock;

class LeftArm : public hardware_interface::SystemInterface {
 public:
  ~LeftArm() override { disable(); if (monitor_ >= 0) ::close(monitor_); }

  Callback on_init(const hardware_interface::HardwareInfo& info) override {
    if (SystemInterface::on_init(info) != Callback::SUCCESS) return Callback::ERROR;
    try {
      if (info.joints.size() != N) throw std::runtime_error("Exactly seven arm joints required");
      for (size_t i = 0; i < N; ++i) {
        names_[i] = "openarm_left_joint" + std::to_string(i + 1);
        if (info.joints[i].name != names_[i]) throw std::runtime_error("Unexpected left-arm joint order");
        lower_[i] = std::stod(info.hardware_parameters.at("lower" + std::to_string(i + 1)));
        upper_[i] = std::stod(info.hardware_parameters.at("upper" + std::to_string(i + 1)));
        if (!std::isfinite(lower_[i]) || !std::isfinite(upper_[i]) || lower_[i] >= upper_[i])
          throw std::runtime_error("Invalid joint limits");
      }
      interface_ = info.hardware_parameters.at("can_interface");
      // The current physical wiring has been identified as left arm on can1.
      if (interface_ != "can1") throw std::runtime_error("This commissioning entry is restricted to can1");
      const auto allow = info.hardware_parameters.at("allow_motor_enable");
      if (allow != "true" && allow != "false") throw std::runtime_error("Invalid enable flag");
      allow_enable_ = allow == "true";
      arm_ = std::make_unique<openarm::can::socket::OpenArm>(interface_, true);
      using MT = openarm::damiao_motor::MotorType;
      arm_->init_arm_motors({MT::DM8009, MT::DM8009, MT::DM4340, MT::DM4340,
                            MT::DM4310, MT::DM4310, MT::DM4310},
                           {1, 2, 3, 4, 5, 6, 7}, {17, 18, 19, 20, 21, 22, 23}, {});
      // No gripper registration: no gripper mode writes, enables, or commands.
      arm_->set_callback_mode_all(openarm::damiao_motor::CallbackMode::STATE);
      open_monitor();
      RCLCPP_INFO(logger(), "Left arm on can1: motor enable %s; gripper excluded",
                  allow_enable_ ? "REQUESTED" : "BLOCKED (read-only)");
      return Callback::SUCCESS;
    } catch (const std::exception& error) {
      RCLCPP_ERROR(logger(), "%s", error.what());
      return Callback::ERROR;
    }
  }

  Callback on_configure(const rclcpp_lifecycle::State&) override {
    if (!sample()) return Callback::ERROR;
    // Do not take over an already-enabled robot from another process.
    for (const auto status : motor_status_) {
      if (status != 0) {
        RCLCPP_ERROR(logger(), "Motor already enabled; refusing takeover");
        return Callback::ERROR;
      }
    }
    return Callback::SUCCESS;
  }

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override {
    std::vector<hardware_interface::StateInterface> result;
    for (size_t i = 0; i < N; ++i) {
      result.emplace_back(names_[i], "position", &position_[i]);
      result.emplace_back(names_[i], "velocity", &velocity_[i]);
      result.emplace_back(names_[i], "effort", &effort_[i]);
    }
    return result;
  }

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override {
    std::vector<hardware_interface::CommandInterface> result;
    for (size_t i = 0; i < N; ++i) result.emplace_back(names_[i], "position", &command_[i]);
    return result;
  }

  Callback on_activate(const rclcpp_lifecycle::State&) override {
    if (!sample()) return Callback::ERROR;
    for (size_t i = 0; i < N; ++i) {
      if (position_[i] < lower_[i] || position_[i] > upper_[i]) {
        RCLCPP_ERROR(logger(), "Joint %zu feedback is outside the left model's limits", i + 1);
        return Callback::ERROR;
      }
    }
    reference_ = sent_ = command_ = position_;
    active_ = true;
    if (!allow_enable_) return Callback::SUCCESS;
    // Seed the present pose with zero gains before enabling, then ramp gains.
    try {
      transmit(0.0);
      enabled_ = true;  // Cleanup must also cover a partial enable failure.
      arm_->enable_all();
      transmit(0.0);
      activated_at_ = last_write_ = Clock::now();
      RCLCPP_WARN(logger(), "LEFT ARM ENABLED: current-pose hold; 1 deg/s command cap; +/-3 deg window");
      return Callback::SUCCESS;
    } catch (const std::exception& error) {
      RCLCPP_ERROR(logger(), "Enable failed: %s", error.what());
      disable();
      return Callback::ERROR;
    }
  }

  Callback on_deactivate(const rclcpp_lifecycle::State&) override {
    active_ = false;
    disable();
    return Callback::SUCCESS;
  }
  Callback on_shutdown(const rclcpp_lifecycle::State&) override {
    active_ = false;
    disable();
    return Callback::SUCCESS;
  }
  Callback on_error(const rclcpp_lifecycle::State&) override {
    active_ = false;
    disable();
    return Callback::SUCCESS;
  }

  Result read(const rclcpp::Time&, const rclcpp::Duration&) override {
    if (!sample()) { disable(); return Result::ERROR; }
    if (enabled_) {
      for (size_t i = 0; i < N; ++i) {
        // Bound actual motion as well as the requested target.
        if (!tracking_ok(position_[i], reference_[i], sent_[i]) ||
            motor_status_[i] != 1) {
          RCLCPP_ERROR(logger(), "Joint %zu motion/status guard tripped; disabling", i + 1);
          disable();
          return Result::ERROR;
        }
      }
    }
    return Result::OK;
  }

  Result write(const rclcpp::Time&, const rclcpp::Duration&) override {
    if (!active_ || !enabled_) return Result::OK;  // Hard read-only gate.
    const auto now = Clock::now();
    const double elapsed = std::chrono::duration<double>(now - last_write_).count();
    if (!bounded_step(command_, reference_, lower_, upper_, elapsed, sent_)) {
      RCLCPP_ERROR(logger(), "Invalid target, limit violation or loop pause >100 ms; disabling");
      disable();
      return Result::ERROR;
    }
    const double ramp = std::clamp(std::chrono::duration<double>(now - activated_at_).count() / 2.0, 0.0, 1.0);
    try { transmit(ramp); }
    catch (const std::exception& error) {
      RCLCPP_ERROR(logger(), "CAN write failed: %s", error.what());
      disable();
      return Result::ERROR;
    }
    last_write_ = now;
    return Result::OK;
  }

 private:
  static constexpr size_t N = 7;
  std::array<std::string, N> names_;
  std::array<uint8_t, N> motor_status_{};
  std::array<double, N> position_{}, velocity_{}, effort_{}, command_{}, reference_{}, sent_{}, lower_{}, upper_{};
  // J1-J6: official v2 gains. J7: the peer's 30/1.5, approached in two
  // tuning steps after the 10/0.5 and 20/1.0 trials undertracked.
  // No gravity feedforward. Holding ability still requires on-site verification.
  const std::array<double, N> kp_{70, 70, 70, 60, 10, 10, 30};
  const std::array<double, N> kd_{2.75, 2.5, 2.0, 2.0, 0.7, 0.6, 1.5};
  std::unique_ptr<openarm::can::socket::OpenArm> arm_;
  std::string interface_;
  int monitor_ = -1;
  bool allow_enable_ = false, enabled_ = false, active_ = false;
  Clock::time_point activated_at_, last_write_;
  rclcpp::Logger logger() const { return rclcpp::get_logger("OpenArmLeftCommission"); }

  void open_monitor() {
    monitor_ = ::socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK, CAN_RAW);
    if (monitor_ < 0) throw std::runtime_error("Cannot open CAN feedback monitor");
    int fd = 1;
    if (::setsockopt(monitor_, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &fd, sizeof(fd)) < 0)
      throw std::runtime_error("Cannot enable CAN-FD monitoring");
    std::array<can_filter, N> filters{};
    for (size_t i = 0; i < N; ++i) filters[i] = {static_cast<canid_t>(17 + i), CAN_SFF_MASK};
    if (::setsockopt(monitor_, SOL_CAN_RAW, CAN_RAW_FILTER, filters.data(), sizeof(filters)) < 0)
      throw std::runtime_error("Cannot set CAN filters");
    ifreq request{};
    std::strncpy(request.ifr_name, interface_.c_str(), IFNAMSIZ - 1);
    if (::ioctl(monitor_, SIOCGIFINDEX, &request) < 0) throw std::runtime_error("CAN interface missing");
    sockaddr_can address{};
    address.can_family = AF_CAN;
    address.can_ifindex = request.ifr_ifindex;
    if (::bind(monitor_, reinterpret_cast<sockaddr*>(&address), sizeof(address)) < 0)
      throw std::runtime_error("Cannot bind CAN monitor");
  }

  bool sample() {
    try {
      canfd_frame frame{};
      while (::recv(monitor_, &frame, sizeof(frame), MSG_DONTWAIT) > 0) {}
      arm_->refresh_all();
      std::array<bool, N> fresh{};
      size_t count = 0;
      const auto deadline = Clock::now() + std::chrono::milliseconds(30);
      while (count < N && Clock::now() < deadline) {
        pollfd item{monitor_, POLLIN, 0};
        const int remaining = std::max(1, static_cast<int>(
          std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now()).count()));
        if (::poll(&item, 1, remaining) <= 0) break;
        const auto size = ::recv(monitor_, &frame, sizeof(frame), MSG_DONTWAIT);
        if (size >= static_cast<ssize_t>(CAN_MTU) && frame.len == 8 && frame.can_id >= 17 && frame.can_id <= 23) {
          const auto index = frame.can_id - 17;
          if ((frame.data[0] & 0x0F) != index + 1)
            throw std::runtime_error("Motor ID in reply payload does not match response CAN ID");
          motor_status_[index] = frame.data[0] >> 4;
          if (!fresh[index]) { fresh[index] = true; ++count; }
        }
      }
      if (count != N || !arm_->is_bus_healthy() || !arm_->is_link_running())
        throw std::runtime_error("Missing fresh replies from all seven joints or CAN link unhealthy");
      arm_->recv_all(5000);
      const auto& motors = arm_->get_arm().get_motors();
      for (size_t i = 0; i < N; ++i) {
        position_[i] = motors[i].get_position();
        velocity_[i] = motors[i].get_velocity();
        effort_[i] = motors[i].get_torque();
        if (!std::isfinite(position_[i]) || !std::isfinite(velocity_[i]) ||
            !std::isfinite(effort_[i]) || motor_status_[i] > 1)
          throw std::runtime_error("Invalid motor feedback or reported motor fault");
      }
      return true;
    } catch (const std::exception& error) {
      RCLCPP_ERROR(logger(), "%s", error.what());
      return false;
    }
  }

  void transmit(double ramp) {
    std::vector<openarm::damiao_motor::MITParam> parameters;
    for (size_t i = 0; i < N; ++i)
      parameters.push_back({kp_[i] * ramp, kd_[i] * ramp, sent_[i], 0.0, 0.0});
    arm_->get_arm().mit_control_all(parameters);
  }

  void disable() noexcept {
    if (!enabled_ || !arm_) return;
    // Best effort only: a broken CAN/USB connection requires the physical stop.
    try { for (int i = 0; i < 3; ++i) arm_->disable_all(); }
    catch (...) { RCLCPP_ERROR(logger(), "CAN disable failed; use the physical stop/power disconnect"); }
    enabled_ = false;
  }
};
}  // namespace openarm_left_commission
PLUGINLIB_EXPORT_CLASS(openarm_left_commission::LeftArm, hardware_interface::SystemInterface)
