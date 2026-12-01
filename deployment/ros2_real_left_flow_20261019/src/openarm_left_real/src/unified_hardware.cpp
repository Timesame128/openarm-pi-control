// Derived from the prior local left-arm commissioning adapter and the official
// Enactic OpenArm CAN integration. Copyright 2025 Enactic, Inc.; local changes 2026.
// Apache-2.0, https://www.apache.org/licenses/LICENSE-2.0
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <memory>
#include <net/if.h>
#include <poll.h>
#include <stdexcept>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>
#include <vector>
#include <openarm/can/socket/openarm.hpp>
#include <openarm/damiao_motor/dm_motor_control.hpp>
#include "hardware_interface/system_interface.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "motion_limits.hpp"

namespace openarm_left_real {
using Callback = hardware_interface::CallbackReturn;
using Result = hardware_interface::return_type;
using Clock = std::chrono::steady_clock;
inline int64_t steady_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
}
class UnifiedLeft : public hardware_interface::SystemInterface {
 public:
  ~UnifiedLeft() override {
    disable();
    if (guard_executor_) guard_executor_->cancel();
    if (guard_thread_.joinable()) guard_thread_.join();
    if (monitor_ >= 0) ::close(monitor_);
  }
  Callback on_init(const hardware_interface::HardwareInfo& info) override {
    if (SystemInterface::on_init(info) != Callback::SUCCESS) return Callback::ERROR;
    try {
      if (info.joints.size() != 8) throw std::runtime_error("Exactly eight left motor interfaces required");
      for (size_t i = 0; i < 8; ++i) {
        names_[i] = i == 7 ? "openarm_left_gripper_motor_joint" : "openarm_left_joint" + std::to_string(i + 1);
        if (info.joints[i].name != names_[i]) throw std::runtime_error("Wrong joint order or gripper units");
        lower_[i] = std::stod(info.hardware_parameters.at("lower" + std::to_string(i + 1)));
        upper_[i] = std::stod(info.hardware_parameters.at("upper" + std::to_string(i + 1)));
        if (!std::isfinite(lower_[i]) || !std::isfinite(upper_[i]) || lower_[i] >= upper_[i])
          throw std::runtime_error("Invalid motor limits");
      }
      if (info.hardware_parameters.at("can_interface") != "can1") throw std::runtime_error("Only left CAN1 is allowed");
      const auto allow = info.hardware_parameters.at("allow_motor_enable");
      if (allow != "true" && allow != "false") throw std::runtime_error("Invalid enable flag");
      allow_enable_ = allow == "true";
      arm_ = std::make_unique<openarm::can::socket::OpenArm>("can1", true);
      using MT = openarm::damiao_motor::MotorType;
      arm_->init_arm_motors({MT::DM8009, MT::DM8009, MT::DM4340, MT::DM4340,
                            MT::DM4310, MT::DM4310, MT::DM4310, MT::DM4310},
                           {1,2,3,4,5,6,7,8}, {17,18,19,20,21,22,23,24}, {});
      // Empty mode vector is intentional. Read the existing modes, never write them.
      arm_->set_callback_mode_all(openarm::damiao_motor::CallbackMode::PARAM);
      arm_->query_param_all(10);
      std::this_thread::sleep_for(std::chrono::milliseconds(40));
      arm_->recv_all(5000);
      for (const auto& motor : arm_->get_arm().get_motors())
        if (motor.get_param(10) != 1.0) throw std::runtime_error("All eight existing modes must be MIT; no parameters changed");
      arm_->set_callback_mode_all(openarm::damiao_motor::CallbackMode::STATE);
      open_monitor();
      guard_node_ = std::make_shared<rclcpp::Node>("hardware_guard", "/openarm_left_real");
      heartbeat_ = guard_node_->create_subscription<std_msgs::msg::Empty>(
          "/openarm_left_real/control/heartbeat", 1,
          [this](std_msgs::msg::Empty::ConstSharedPtr) { heartbeat_ns_.store(steady_ns()); });
      stop_service_ = guard_node_->create_service<std_srvs::srv::Trigger>(
          "/openarm_left_real/control/stop",
          [this](std::shared_ptr<std_srvs::srv::Trigger::Request>,
                 std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
            stop_requested_.store(true);
            response->success = true; response->message = "Disable requested; verify raw feedback";
          });
      guard_executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
      guard_executor_->add_node(guard_node_);
      guard_thread_ = std::thread([this] {
        try { guard_executor_->spin(); }
        catch (...) { stop_requested_.store(true); }
      });
      RCLCPP_INFO(logger(), "Unified CAN1 owner; 8 raw motor angles; enable %s", allow_enable_ ? "REQUESTED" : "BLOCKED");
      return Callback::SUCCESS;
    } catch (const std::exception& e) { RCLCPP_ERROR(logger(), "%s", e.what()); return Callback::ERROR; }
  }
  Callback on_configure(const rclcpp_lifecycle::State&) override {
    if (!sample()) return Callback::ERROR;
    for (auto status : status_) if (status != 0) return Callback::ERROR;
    return Callback::SUCCESS;
  }
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override {
    std::vector<hardware_interface::StateInterface> result;
    for (size_t i = 0; i < 8; ++i) {
      result.emplace_back(names_[i], "position", &position_[i]);
      result.emplace_back(names_[i], "velocity", &velocity_[i]);
      result.emplace_back(names_[i], "effort", &effort_[i]);
    }
    return result;
  }
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override {
    std::vector<hardware_interface::CommandInterface> result;
    for (size_t i = 0; i < 8; ++i) result.emplace_back(names_[i], "position", &command_[i]);
    return result;
  }
  Callback on_activate(const rclcpp_lifecycle::State&) override {
    if (!sample()) return Callback::ERROR;
    for (size_t i = 0; i < 8; ++i)
      if (status_[i] != 0 || position_[i] < lower_[i] || position_[i] > upper_[i]) return Callback::ERROR;
    anchor_ = sent_ = command_ = position_;
    active_ = true;
    if (!allow_enable_) return Callback::SUCCESS;
    const auto wait_until = Clock::now() + std::chrono::seconds(2);
    while (!heartbeat_fresh() && Clock::now() < wait_until) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    if (!heartbeat_fresh() || stop_requested_) { active_ = false; return Callback::ERROR; }
    try {
      transmit(0);
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
      enabled_ = true; arm_->enable_all();
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
      transmit(0);
      activated_ = last_write_ = Clock::now();
      RCLCPP_WARN(logger(), "8 MOTORS ENABLED AT CURRENT POSE; heartbeat 0.8s; session cap 45s; no homing");
      return Callback::SUCCESS;
    } catch (...) { disable(); return Callback::ERROR; }
  }
  Callback on_deactivate(const rclcpp_lifecycle::State&) override { active_ = false; disable(); return Callback::SUCCESS; }
  Callback on_shutdown(const rclcpp_lifecycle::State&) override { active_ = false; disable(); return Callback::SUCCESS; }
  Callback on_error(const rclcpp_lifecycle::State&) override { active_ = false; disable(); return Callback::SUCCESS; }
  Result read(const rclcpp::Time&, const rclcpp::Duration&) override {
    if (!sample()) { disable(); return Result::ERROR; }
    if (enabled_) for (size_t i = 0; i < 8; ++i) {
      if (status_[i] != 1 || !tracking_ok(i, position_[i], anchor_[i], sent_[i], effort_[i])) {
        RCLCPP_ERROR(logger(), "Feedback guard tripped on motor %zu", i + 1);
        disable(); return Result::ERROR;
      }
    }
    return Result::OK;
  }
  Result write(const rclcpp::Time&, const rclcpp::Duration&) override {
    if (!active_ || !enabled_) return Result::OK;
    const auto now = Clock::now();
    const double elapsed = std::chrono::duration<double>(now - last_write_).count();
    const double age = std::chrono::duration<double>(now - activated_).count();
    if (!heartbeat_fresh() || stop_requested_ || age > 45 ||
        !bounded_step(command_, anchor_, lower_, upper_, elapsed, sent_)) {
      RCLCPP_ERROR(logger(), "Timing, heartbeat, stop or command guard tripped; disabling all 8 motors");
      disable(); return Result::ERROR;
    }
    try { transmit(std::clamp(age / 2, 0.0, 1.0)); }
    catch (...) { disable(); return Result::ERROR; }
    last_write_ = now;
    return Result::OK;
  }
 private:
  std::array<std::string, 8> names_;
  std::array<uint8_t, 8> status_{};
  Pose position_{}, velocity_{}, effort_{}, command_{}, anchor_{}, sent_{}, lower_{}, upper_{};
  const Pose kp_{70,70,70,60,10,10,30,5};
  const Pose kd_{2.75,2.5,2,2,0.7,0.6,1.5,0.1};
  std::unique_ptr<openarm::can::socket::OpenArm> arm_;
  int monitor_ = -1;
  bool allow_enable_ = false, enabled_ = false, active_ = false;
  std::atomic<int64_t> heartbeat_ns_{0};
  std::atomic<bool> stop_requested_{false};
  rclcpp::Node::SharedPtr guard_node_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr heartbeat_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_service_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> guard_executor_;
  std::thread guard_thread_;
  Clock::time_point activated_, last_write_;
  rclcpp::Logger logger() const { return rclcpp::get_logger("OpenArmUnifiedLeft"); }
  bool heartbeat_fresh() const { const auto stamp = heartbeat_ns_.load(); return stamp > 0 && steady_ns() - stamp < 800000000; }
  void open_monitor() {
    monitor_ = ::socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK, CAN_RAW);
    int fd = 1;
    if (monitor_ < 0 || ::setsockopt(monitor_, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &fd, sizeof(fd)) < 0)
      throw std::runtime_error("Cannot open CAN-FD monitor");
    std::array<can_filter, 8> filters{};
    for (size_t i = 0; i < 8; ++i) filters[i] = {static_cast<canid_t>(17 + i), CAN_SFF_MASK};
    if (::setsockopt(monitor_, SOL_CAN_RAW, CAN_RAW_FILTER, filters.data(), sizeof(filters)) < 0)
      throw std::runtime_error("Cannot set CAN filters");
    ifreq request{}; std::strncpy(request.ifr_name, "can1", IFNAMSIZ - 1);
    if (::ioctl(monitor_, SIOCGIFINDEX, &request) < 0) throw std::runtime_error("CAN1 missing");
    sockaddr_can address{}; address.can_family = AF_CAN; address.can_ifindex = request.ifr_ifindex;
    if (::bind(monitor_, reinterpret_cast<sockaddr*>(&address), sizeof(address)) < 0)
      throw std::runtime_error("Cannot bind CAN monitor");
  }
  bool sample() {
    try {
      canfd_frame frame{};
      while (::recv(monitor_, &frame, sizeof(frame), MSG_DONTWAIT) > 0) {}
      arm_->refresh_all();
      std::array<bool, 8> fresh{}; size_t count = 0;
      const auto deadline = Clock::now() + std::chrono::milliseconds(30);
      while (count < 8 && Clock::now() < deadline) {
        pollfd item{monitor_, POLLIN, 0};
        const int wait = std::max(1, static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now()).count()));
        if (::poll(&item, 1, wait) <= 0) break;
        if (::recv(monitor_, &frame, sizeof(frame), MSG_DONTWAIT) < static_cast<ssize_t>(CAN_MTU) || frame.len != 8 || frame.can_id < 17 || frame.can_id > 24) continue;
        const auto i = frame.can_id - 17;
        if ((frame.data[0] & 15) != i + 1) throw std::runtime_error("Reply ID mismatch");
        const auto parsed = openarm::damiao_motor::CanPacketDecoder::parse_motor_state_data(
            arm_->get_arm().get_motors()[i], std::vector<uint8_t>(frame.data, frame.data + 8));
        position_[i] = parsed.position; velocity_[i] = parsed.velocity; effort_[i] = parsed.torque;
        status_[i] = frame.data[0] >> 4;
        if (!parsed.valid || !std::isfinite(position_[i]) || !std::isfinite(velocity_[i]) ||
            !std::isfinite(effort_[i]) || status_[i] > 1) throw std::runtime_error("Invalid feedback or motor fault");
        if (!fresh[i]) { fresh[i] = true; ++count; }
      }
      arm_->recv_all(0);
      if (count != 8 || !arm_->is_bus_healthy() || !arm_->is_link_running())
        throw std::runtime_error("CAN feedback guard: fresh=" + std::to_string(count) +
                                 ", last_write_errno=" + std::to_string(arm_->get_bus_status().last_write_errno));
      return true;
    } catch (const std::exception& e) { RCLCPP_ERROR(logger(), "%s", e.what()); return false; }
  }
  void transmit(double ramp) {
    // The current USB adapter has a 10-frame host queue. Pace frames instead
    // of overflowing it with back-to-back eight-axis activation bursts.
    for (size_t i = 0; i < 8; ++i) {
      arm_->get_arm().mit_control_one(i, {kp_[i] * ramp, kd_[i] * ramp, sent_[i], 0, 0});
      std::this_thread::sleep_for(std::chrono::microseconds(250));
    }
    if (!arm_->is_bus_healthy()) throw std::runtime_error("CAN write failed; refusing further control");
  }
  void disable() noexcept {
    if (!enabled_ || !arm_) return;
    try {
      for (int i = 0; i < 3; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(3));
        arm_->disable_all();
      }
    }
    catch (...) { RCLCPP_ERROR(logger(), "CAN disable failed; use physical stop"); }
    enabled_ = false;
  }
};
}  // namespace openarm_left_real
PLUGINLIB_EXPORT_CLASS(openarm_left_real::UnifiedLeft, hardware_interface::SystemInterface)
