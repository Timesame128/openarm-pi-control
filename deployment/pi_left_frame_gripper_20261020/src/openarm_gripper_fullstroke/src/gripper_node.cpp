// Local ROS2 commissioning adapter using the official OpenArm CAN SDK.
// Apache-2.0; see the package LICENSE and upstream attribution.
#include <algorithm>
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
#include <openarm/can/socket/openarm.hpp>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "std_msgs/msg/empty.hpp"
#include "stroke_guard.hpp"

using Clock = std::chrono::steady_clock;
class GripperCommission : public rclcpp::Node {
 public:
  GripperCommission() : Node("openarm_gripper_commission") {
    const bool allow = declare_parameter<bool>("allow_motor_enable", false);
    allow_ = allow;
    endpoint_ = declare_parameter<double>("target_rad", 0.0);
    arm_ = std::make_unique<openarm::can::socket::OpenArm>("can1", true);
    arm_->init_arm_motors({openarm::damiao_motor::MotorType::DM4310}, {8}, {24}, {});
    // Verify the current mode rather than writing a mode or calibration register.
    arm_->set_callback_mode_all(openarm::damiao_motor::CallbackMode::PARAM);
    arm_->query_param_all(10);
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    arm_->recv_all(5000);
    if (arm_->get_arm().get_motors()[0].get_param(10) != 1.0)
      throw std::runtime_error("Gripper is not in the expected MIT mode; no mode was changed");
    arm_->set_callback_mode_all(openarm::damiao_motor::CallbackMode::STATE);
    monitor_ = ::socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK, CAN_RAW);
    if (monitor_ < 0) throw std::runtime_error("Cannot open gripper feedback monitor");
    int use_fd = 1;
    can_filter filter{24, CAN_SFF_MASK};
    if (::setsockopt(monitor_, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &use_fd, sizeof(use_fd)) < 0 ||
        ::setsockopt(monitor_, SOL_CAN_RAW, CAN_RAW_FILTER, &filter, sizeof(filter)) < 0)
      throw std::runtime_error("Cannot configure gripper monitor");
    ifreq request{};
    std::strncpy(request.ifr_name, "can1", IFNAMSIZ - 1);
    if (::ioctl(monitor_, SIOCGIFINDEX, &request) < 0) throw std::runtime_error("can1 missing");
    sockaddr_can address{};
    address.can_family = AF_CAN;
    address.can_ifindex = request.ifr_ifindex;
    if (::bind(monitor_, reinterpret_cast<sockaddr*>(&address), sizeof(address)) < 0)
      throw std::runtime_error("Cannot bind gripper monitor");
    sample();
    reference_ = q_;
    target_ = sent_ = std::clamp(q_, 0.0, 0.7854);
    if (!valid_stroke_target(reference_, endpoint_))
      throw std::runtime_error("Only the two official usable endpoints are accepted");
    if (status_ != 0)
      throw std::runtime_error("Gripper already enabled; refusing takeover");
    publisher_ = create_publisher<sensor_msgs::msg::JointState>("/openarm_left/gripper_motor_state", 10);
    step_ = create_service<std_srvs::srv::SetBool>("/openarm_left/gripper/step",
      [this](std::shared_ptr<std_srvs::srv::SetBool::Request> request,
             std::shared_ptr<std_srvs::srv::SetBool::Response> response) {
        response->success = allow_ && !fault_ && !enabled_ && request->data &&
          std::chrono::duration<double>(Clock::now() - heartbeat_at_).count() < 0.4;
        if (response->success) {
          target_ = endpoint_;
          activated_ = last_ = Clock::now();
          transmit(0);
          enabled_ = true;
          try { arm_->enable_all(); transmit(0); }
          catch (...) { fault_ = true; disable(); response->success = false; }
        }
        response->message = response->success ? "Bounded motor-angle target accepted" : "Gripper not enabled or faulted";
      });
    stop_ = create_service<std_srvs::srv::Trigger>("/openarm_left/gripper/stop",
      [this](std::shared_ptr<std_srvs::srv::Trigger::Request>,
             std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        allow_ = false; disable(); response->success = true; response->message = "Motor 8 disable requested; check feedback";
      });
    heartbeat_ = create_subscription<std_msgs::msg::Empty>("/openarm_left/gripper/heartbeat", 1,
      [this](std_msgs::msg::Empty::ConstSharedPtr) { heartbeat_at_ = Clock::now(); });
    activated_ = last_ = Clock::now();
    heartbeat_at_ = Clock::now() - std::chrono::seconds(10);
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this] { tick(); });
    RCLCPP_INFO(get_logger(), "Motor 8 only; endpoint=%f; allow=%d; awaiting start and heartbeat", endpoint_, allow);

  }

  ~GripperCommission() override { disable(); if (monitor_ >= 0) ::close(monitor_); }

 private:
  static constexpr double SPEED = 0.025;
  std::unique_ptr<openarm::can::socket::OpenArm> arm_;
  int monitor_ = -1;
  bool enabled_ = false, fault_ = false, allow_ = false;
  uint8_t status_ = 0xFF;
  double reference_ = 0, target_ = 0, sent_ = 0, q_ = 0, dq_ = 0, torque_ = 0;
  double endpoint_ = 0;
  Clock::time_point activated_, last_, heartbeat_at_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr heartbeat_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr step_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_;
  rclcpp::TimerBase::SharedPtr timer_;

  void sample() {
    canfd_frame frame{};
    while (::recv(monitor_, &frame, sizeof(frame), MSG_DONTWAIT) > 0) {}
    arm_->refresh_all();
    pollfd item{monitor_, POLLIN, 0};
    if (::poll(&item, 1, 30) <= 0 ||
        ::recv(monitor_, &frame, sizeof(frame), MSG_DONTWAIT) < static_cast<ssize_t>(CAN_MTU) ||
        frame.can_id != 24 || frame.len != 8 || (frame.data[0] & 0x0F) != 8)
      throw std::runtime_error("No fresh gripper feedback");
    status_ = frame.data[0] >> 4;
    arm_->recv_all(5000);
    const auto& motor = arm_->get_arm().get_motors()[0];
    q_ = motor.get_position(); dq_ = motor.get_velocity(); torque_ = motor.get_torque();
    if (!std::isfinite(q_) || !std::isfinite(dq_) || !std::isfinite(torque_) || status_ > 1) {
      RCLCPP_ERROR(get_logger(), "q=%f dq=%f torque=%f raw_status=%u", q_, dq_, torque_, status_);
      throw std::runtime_error("Invalid gripper state or motor fault");
    }
  }

  void tick() {
    try {
      sample();
      const auto now = Clock::now();
      const auto elapsed = std::chrono::duration<double>(now - last_).count();
      const auto age = std::chrono::duration<double>(now - activated_).count();
      if (enabled_) {
        if (!safe_stroke_feedback(q_, dq_, torque_, sent_, status_, elapsed, age,
              std::chrono::duration<double>(now - heartbeat_at_).count()))
          throw std::runtime_error("Gripper position, torque, timing or status guard tripped");
        const double step = SPEED * std::clamp(elapsed, 0.0, 0.02);
        sent_ += std::clamp(target_ - sent_, -step, step);
        transmit(std::clamp(age / 2.0, 0.0, 1.0));
      }
      last_ = now;
      sensor_msgs::msg::JointState state;
      state.header.stamp = get_clock()->now();
      state.header.frame_id = "left_gripper_motor";
      state.name = {"openarm_left_gripper_motor_joint"};
      state.position = {q_}; state.velocity = {dq_}; state.effort = {torque_};
      publisher_->publish(state);
    } catch (const std::exception& error) {
      fault_ = true; disable(); timer_->cancel();
      RCLCPP_ERROR(get_logger(), "%s; gripper disabled", error.what());
    }
  }

  void transmit(double ramp) {
    // Limit the proportional torque demand while overcoming static friction.
    // Kd stays 0.1; no feedforward, mode write, or motor-zero write.
    arm_->get_arm().mit_control_all({{bounded_kp(sent_ - q_, ramp), 0.1 * ramp, sent_, 0.0, 0.0}});
  }
  void disable() noexcept {
    if (!enabled_) return;
    try { for (int i = 0; i < 3; ++i) arm_->disable_all(); }
    catch (...) { RCLCPP_ERROR(get_logger(), "Disable failed; use physical stop"); }
    enabled_ = false;
  }
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try { rclcpp::spin(std::make_shared<GripperCommission>()); }
  catch (const std::exception& error) {
    RCLCPP_ERROR(rclcpp::get_logger("gripper_commission"), "%s", error.what());
    rclcpp::shutdown(); return 1;
  }
  rclcpp::shutdown();
  return 0;
}
