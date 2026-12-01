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
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "motion_limits.hpp"
#include "gravity_model.hpp"
#include "bounded_target.hpp"
#include "peer_j4_bridge.hpp"

namespace openarm_left_peer_recovery {
using Callback = hardware_interface::CallbackReturn;
using Result = hardware_interface::return_type;
using Clock = std::chrono::steady_clock;
inline int64_t steady_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
}
class DirectionLeft : public hardware_interface::SystemInterface {
 public:
  ~DirectionLeft() override {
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
      for (size_t i = 0; i < 8; ++i) {
        kp_[i] = std::stod(info.hardware_parameters.at("kp" + std::to_string(i+1)));
        kd_[i] = std::stod(info.hardware_parameters.at("kd" + std::to_string(i+1)));
      }
      if (!peer_gains_match(kp_, kd_)) throw std::runtime_error("Peer gain profile mismatch");
      if (info.hardware_parameters.at("can_interface") != "can1") throw std::runtime_error("Only left CAN1 is allowed");
      const auto allow = info.hardware_parameters.at("allow_motor_enable");
      if (allow != "true" && allow != "false") throw std::runtime_error("Invalid enable flag");
      allow_enable_ = allow == "true";
      if (allow_enable_) for (size_t i = 0; i < 8; ++i) {
        expected_[i] = std::stod(info.hardware_parameters.at("expected" + std::to_string(i + 1)));
        if (!std::isfinite(expected_[i])) throw std::runtime_error("Invalid reviewed anchor");
      }
      const auto selected = std::stoi(info.hardware_parameters.at("direction_joint"));
      if (selected != 4) throw std::runtime_error("This entry only permits J4");
      selected_ = static_cast<size_t>(selected - 1);
      excursion_deg_ = std::stod(info.hardware_parameters.at("excursion_deg"));
      if (excursion_deg_ != .5 && excursion_deg_ != 1. && excursion_deg_ != 3.) throw std::runtime_error("Invalid staged amplitude");
      session_cap_ = excursion_deg_ == 3. ? 65. : 40.;
      gravity_.load(info.hardware_parameters.at("gravity_model"));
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
      guard_node_ = std::make_shared<rclcpp::Node>("hardware_guard", "/openarm_left_peer_recovery");
      anchor_pub_ = guard_node_->create_publisher<std_msgs::msg::Float64MultiArray>(
          "/openarm_left_peer_recovery/control/anchor", rclcpp::QoS(1).transient_local());
      gravity_pub_ = guard_node_->create_publisher<std_msgs::msg::Float64MultiArray>(
          "/openarm_left_peer_recovery/control/gravity_preview", rclcpp::QoS(1).transient_local());
      heartbeat_ = guard_node_->create_subscription<std_msgs::msg::Empty>(
          "/openarm_left_peer_recovery/control/heartbeat", 1,
          [this](std_msgs::msg::Empty::ConstSharedPtr) { heartbeat_ns_.store(steady_ns()); });
      stop_service_ = guard_node_->create_service<std_srvs::srv::Trigger>(
          "/openarm_left_peer_recovery/control/stop",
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
      if (status_[i] != 0 || position_[i] < lower_[i] || position_[i] > upper_[i] ||
          (allow_enable_ && std::abs(position_[i] - expected_[i]) > .003)) return Callback::ERROR;
    anchor_ = sent_ = command_ = wire_ = position_;
    peer_bridge_=PeerJ4Bridge{};previous_wire_=anchor_[3];previous_ff_=0.;previous_logical_=anchor_[3];
    target_guard_.reset(anchor_[3]);
    gravity_anchor_ = gravity_.evaluate(anchor_);
    for(size_t i=0;i<7;++i){
      const double shift=std::abs(gravity_anchor_[i]/kp_[i]);
      const double speed=(i==3?.25:.1)*DEG;
      if(std::abs(gravity_anchor_[i])>2.95 || shift>1.05*DEG || .75*shift>speed ||
          anchor_[i]-gravity_anchor_[i]/kp_[i]<lower_[i] ||
          anchor_[i]-gravity_anchor_[i]/kp_[i]>upper_[i]) return Callback::ERROR;
    }
    std_msgs::msg::Float64MultiArray gravity_message;
    gravity_message.data.assign(gravity_anchor_.begin(),gravity_anchor_.begin()+7);
    gravity_pub_->publish(gravity_message);
    std_msgs::msg::Float64MultiArray anchor_message;
    anchor_message.data.assign(anchor_.begin(), anchor_.end());
    anchor_pub_->publish(anchor_message);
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
      RCLCPP_WARN(logger(), "8 MOTORS ENABLED AT CURRENT POSE; heartbeat 0.8s; bounded session cap; no homing");
      return Callback::SUCCESS;
    } catch (...) { disable(); return Callback::ERROR; }
  }
  Callback on_deactivate(const rclcpp_lifecycle::State&) override { active_ = false; disable(); return Callback::SUCCESS; }
  Callback on_shutdown(const rclcpp_lifecycle::State&) override { active_ = false; disable(); return Callback::SUCCESS; }
  Callback on_error(const rclcpp_lifecycle::State&) override { active_ = false; disable(); return Callback::SUCCESS; }
  Result read(const rclcpp::Time&, const rclcpp::Duration&) override {
    if (!sample()) { disable(); return Result::ERROR; }
    if (enabled_) for (size_t i = 0; i < 8; ++i) {
      if (status_[i] != 1 || !tracking_ok(i, position_[i], anchor_[i], sent_[i], effort_[i], selected_, excursion_deg_)) {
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
    if (!heartbeat_fresh() || stop_requested_ || age > session_cap_ ||
        !bounded_step(command_, anchor_, lower_, upper_, elapsed, sent_, selected_, excursion_deg_)) {
      RCLCPP_ERROR(logger(), "Timing, heartbeat, stop or command guard tripped; disabling all 8 motors");
      disable(); return Result::ERROR;
    }
    const double ramp = std::clamp(age / 2, 0.0, 1.0);
    const double alpha=handover_alpha(age);
    const double bias_weight=cancellation_bias_weight(age);
    try { ff_=gravity_.evaluate(position_); }
    catch(const std::exception& e) {RCLCPP_ERROR(logger(),"%s",e.what());disable();return Result::ERROR;}
    wire_=sent_;
    for(size_t i=0;i<7;++i){
      // Cancel only during handover, then smoothly release the temporary cancellation.
      wire_[i]-=bias_weight*gravity_anchor_[i]/kp_[i];ff_[i]*=alpha;
      if(wire_[i]<lower_[i]||wire_[i]>upper_[i]){disable();return Result::ERROR;}
    }
    if(age>=8.){
      const double gravity=gravity_.raw()[3];
      if(!peer_bridge_.ready()){
        // Preserve the ACTUAL preceding encoded holding command, not an
        // assumed peer bias or the unencoded interior of a quantization cell.
        const auto encoded=BoundedTarget::encode(arm_->get_arm().get_motors()[3],
            previous_wire_,kp_[3],kd_[3],previous_ff_,position_[3],velocity_[3]);
        // Keep the preceding FF encoder input, as the peer does. Reusing a
        // decoded cell boundary can lose one FF code on re-encoding.
        peer_bridge_.reset(position_[3],encoded.q,gravity,previous_ff_,age);
        previous_logical_=sent_[3];
        RCLCPP_INFO(logger(),"J4 peer reference captured: actual=%.9f encoded_command=%.9f FF=%.6f",position_[3],encoded.q,encoded.ff);
      }else{
        const bool moving=std::abs(sent_[3]-previous_logical_)>1e-10;
        if(!peer_bridge_.update(sent_[3],position_[3],gravity,ff_[3],age,moving)){
          RCLCPP_ERROR(logger(),"Invalid peer J4 bridge update");disable();return Result::ERROR;
        }
        wire_[3]=peer_bridge_.q();ff_[3]=peer_bridge_.ff();
        previous_logical_=sent_[3];
      }
    }
    const double initial_bias=-gravity_anchor_[3]/kp_[3];
    const double wire_lower=std::max(lower_[3],anchor_[3]-.45*DEG+std::min(0.,initial_bias));
    const double wire_upper=std::min(upper_[3],anchor_[3]+(excursion_deg_+.30)*DEG+std::max(0.,initial_bias));
    if(!target_guard_.update(arm_->get_arm().get_motors()[3],wire_[3],position_[3],velocity_[3],
                             kp_[3]*ramp,kd_[3]*ramp,ff_[3],age,wire_lower,wire_upper)){
      RCLCPP_ERROR(logger(),"J4 bounded target stopped: %s; desired=%.8f q=%.8f v=%.8f FF=%.6f peak_encoded_request=%.6f limited=%zu",
                   target_guard_.reason(),wire_[3],position_[3],velocity_[3],ff_[3],
                   target_guard_.peak(),target_guard_.limited_count());
      disable();return Result::ERROR;
    }
    wire_[3]=target_guard_.q();
    try { transmit(ramp); }
    catch (...) { disable(); return Result::ERROR; }
    previous_wire_=wire_[3];previous_ff_=ff_[3];
    last_write_ = now;
    return Result::OK;
  }
 private:
  std::array<std::string, 8> names_;
  std::array<uint8_t, 8> status_{};
  Pose position_{}, velocity_{}, effort_{}, command_{}, anchor_{}, sent_{}, lower_{}, upper_{}, expected_{};
  Pose kp_{}, kd_{}, wire_{}, ff_{}, gravity_anchor_{};
  PeerGravity gravity_;
  BoundedTarget target_guard_;
  PeerJ4Bridge peer_bridge_;
  double previous_wire_=0.,previous_ff_=0.,previous_logical_=0.;
  std::unique_ptr<openarm::can::socket::OpenArm> arm_;
  int monitor_ = -1;
  size_t selected_ = 3;
  double excursion_deg_ = .5, session_cap_ = 40.;
  bool allow_enable_ = false, enabled_ = false, active_ = false;
  std::atomic<int64_t> heartbeat_ns_{0};
  std::atomic<bool> stop_requested_{false};
  rclcpp::Node::SharedPtr guard_node_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr anchor_pub_, gravity_pub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr heartbeat_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_service_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> guard_executor_;
  std::thread guard_thread_;
  Clock::time_point activated_, last_write_;
  rclcpp::Logger logger() const { return rclcpp::get_logger("OpenArmDirectionLeft"); }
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
      arm_->get_arm().mit_control_one(i, {kp_[i] * ramp, kd_[i] * ramp, wire_[i], 0., ff_[i]});
      std::this_thread::sleep_for(std::chrono::microseconds(250));
    }
    if (!arm_->is_bus_healthy()) throw std::runtime_error("CAN write failed; refusing further control");
  }
  void disable() noexcept {
    if (!enabled_ || !arm_) return;
    RCLCPP_INFO(logger(),"J4 encoded request peak=%.8f Nm; bounded frames=%zu; guard=%s",
                target_guard_.peak(),target_guard_.limited_count(),target_guard_.reason());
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
}  // namespace openarm_left_peer_recovery
PLUGINLIB_EXPORT_CLASS(openarm_left_peer_recovery::DirectionLeft, hardware_interface::SystemInterface)
