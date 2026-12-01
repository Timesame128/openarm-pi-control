"""Create an isolated derivative of the commissioned motor-8 node. Never runs it."""
from pathlib import Path
import difflib
import json
import hashlib

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
OLD = ROOT / 'pi_left_calibration_20261019'
PACKAGE = HERE / 'src/openarm_gripper_fullstroke'


def write(path, content):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('x', encoding='utf-8', newline='\n') as f:
        f.write(content)


def change(text, old, new):
    if text.count(old) != 1:
        raise ValueError(f'Expected one source anchor: {old[:100]!r}')
    return text.replace(old, new)


source = (OLD / 'src/openarm_gripper_measurement/src/gripper_node.cpp').read_text()
node = source.replace('measurement_guard.hpp', 'stroke_guard.hpp')
node = change(node, '#include "std_srvs/srv/trigger.hpp"', '#include "std_srvs/srv/trigger.hpp"\n#include "std_msgs/msg/empty.hpp"')
node = change(node, 'offset_ = declare_parameter<double>("target_offset_rad", 0.0);\n    baseline_ = declare_parameter<double>("calibration_anchor_rad", 0.0);',
              'allow_ = allow;\n    endpoint_ = declare_parameter<double>("target_rad", 0.0);')
node = change(node, 'if (!valid_measurement_target(baseline_, reference_, offset_))\n      throw std::runtime_error("Measurement target exceeds local or cumulative range");',
              'if (!valid_stroke_target(reference_, endpoint_))\n      throw std::runtime_error("Only the two official usable endpoints are accepted");')
node = change(node, 'reference_ = target_ = sent_ = q_;', 'reference_ = q_;\n    target_ = sent_ = std::clamp(q_, 0.0, 0.7854);')
node = change(node, 'response->success = enabled_ && !fault_;\n        if (response->success) target_ = reference_ + (request->data ? offset_ : 0.0);', '''response->success = allow_ && !fault_ && !enabled_ && request->data &&
          std::chrono::duration<double>(Clock::now() - heartbeat_at_).count() < 0.4;
        if (response->success) {
          target_ = endpoint_;
          activated_ = last_ = Clock::now();
          transmit(0);
          enabled_ = true;
          try { arm_->enable_all(); transmit(0); }
          catch (...) { fault_ = true; disable(); response->success = false; }
        }''')
node = change(node, 'activated_ = last_ = Clock::now();\n    timer_', '''heartbeat_ = create_subscription<std_msgs::msg::Empty>("/openarm_left/gripper/heartbeat", 1,
      [this](std_msgs::msg::Empty::ConstSharedPtr) { heartbeat_at_ = Clock::now(); });
    activated_ = last_ = Clock::now();
    heartbeat_at_ = Clock::now() - std::chrono::seconds(10);
    timer_''')
begin = node.index('    if (allow) {\n      transmit(0);')
end = node.index('\n  }\n\n  ~GripperCommission', begin)
node = node[:begin] + '''    RCLCPP_INFO(get_logger(), "Motor 8 only; endpoint=%f; allow=%d; awaiting start and heartbeat", endpoint_, allow);
''' + node[end:]
node = change(node, 'bool enabled_ = false, fault_ = false;', 'bool enabled_ = false, fault_ = false, allow_ = false;')
node = change(node, 'double offset_ = 0, baseline_ = 0;', 'double endpoint_ = 0;')
node = change(node, 'Clock::time_point activated_, last_;', 'Clock::time_point activated_, last_, heartbeat_at_;\n  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr heartbeat_;')
node = change(node, '''if (elapsed > 0.1 || age > 25 ||
            q_ < std::min(reference_, reference_ + offset_) - 0.03 ||
            q_ > std::max(reference_, reference_ + offset_) + 0.03 ||
            std::abs(q_ - sent_) > 0.12 || std::abs(torque_) > 0.6 ||
            status_ != 1)''', '''if (!safe_stroke_feedback(q_, dq_, torque_, sent_, status_, elapsed, age,
              std::chrono::duration<double>(now - heartbeat_at_).count()))''')
node = change(node, 'disable(); response->success = true;', 'allow_ = false; disable(); response->success = true;')
node = change(node, 'arm_->get_arm().mit_control_all({{5.0 * ramp, 0.1 * ramp, sent_, 0.0, 0.0}});',
              'arm_->get_arm().mit_control_all({{bounded_kp(sent_ - q_, ramp), 0.1 * ramp, sent_, 0.0, 0.0}});')
write(PACKAGE / 'src/gripper_node.cpp', node)
write(HERE / 'provenance/commissioned_node.diff', ''.join(difflib.unified_diff(source.splitlines(True), node.splitlines(True), fromfile='commissioned_local_measurement', tofile='isolated_official_fullstroke')))
write(HERE / 'provenance/source_hash.json', json.dumps({'source': str(OLD / 'src/openarm_gripper_measurement/src/gripper_node.cpp'), 'sha256': hashlib.sha256(source.encode()).hexdigest()}, indent=2))

write(PACKAGE / 'src/stroke_guard.hpp', '''#pragma once
#include <cmath>
#include <algorithm>
inline double bounded_kp(double error, double ramp) {
  if (!std::isfinite(error) || !std::isfinite(ramp) || ramp < 0 || ramp > 1) return 0;
  return std::min(30.0 * ramp, 0.20 / std::max(std::abs(error), 1e-9));
}
inline bool valid_stroke_target(double start, double target) {
  return std::isfinite(start) && std::isfinite(target) &&
    start >= -0.01 && start <= 0.7954 &&
    (target == 0.0 || target == 0.7854);
}
inline bool safe_stroke_feedback(double q, double dq, double torque, double sent,
                                unsigned status, double dt, double age, double heartbeat_age) {
  return std::isfinite(q) && std::isfinite(dq) && std::isfinite(torque) &&
    std::isfinite(sent) && std::isfinite(dt) && std::isfinite(age) && std::isfinite(heartbeat_age) &&
    q >= -0.015 && q <= 0.8004 && sent >= 0 && sent <= 0.7854 &&
    std::abs(q - sent) <= 0.06 && std::abs(dq) <= 0.5 && std::abs(torque) <= 0.35 &&
    status == 1 && dt >= 0 && dt <= 0.1 && age >= 0 && age <= 45 &&
    heartbeat_age >= 0 && heartbeat_age <= 0.4;
}
''')
write(PACKAGE / 'src/test_guard.cpp', '''#include "stroke_guard.hpp"
#include <limits>
#include <cstdlib>
int main() {
  auto require=[](bool x){ if(!x) std::abort(); };
  require(valid_stroke_target(.21, 0)); require(valid_stroke_target(0, .7854));
  require(!valid_stroke_target(.21, 1.0472)); require(!valid_stroke_target(.21, -.4));
  require(!valid_stroke_target(.9, 0));
  auto good=[](double q=.2,double dq=0,double torque=.1,double sent=.2,unsigned status=1,
               double dt=.02,double age=5,double beat=.1){return safe_stroke_feedback(q,dq,torque,sent,status,dt,age,beat);};
  require(good()); require(!good(.9)); require(!good(.27)); require(!good(.2,.51));
  require(!good(.2,0,.36)); require(!good(.2,0,.1,.2,0));
  require(!good(.2,0,.1,.2,1,.101)); require(!good(.2,0,.1,.2,1,.02,45.1));
  require(!good(.2,0,.1,.2,1,.02,5,.401));
  require(!good(std::numeric_limits<double>::quiet_NaN()));
  for (double e : {-.12,-.06,-.02,-.001,0.,.001,.02,.06,.12})
    for (double r : {0.,.1,.5,1.}) {
      double k=bounded_kp(e,r);
      require(k>=0 && k<=30*r && std::abs(k*e)<=.200000001);
    }
}
''')
cmake = (OLD / 'src/openarm_gripper_measurement/CMakeLists.txt').read_text().replace('openarm_gripper_measurement', 'openarm_gripper_fullstroke').replace('gripper_measurement', 'gripper_fullstroke')
cmake = cmake.replace('find_package(std_srvs REQUIRED)', 'find_package(std_srvs REQUIRED)\nfind_package(std_msgs REQUIRED)').replace('rclcpp sensor_msgs std_srvs)', 'rclcpp sensor_msgs std_srvs std_msgs)')
write(PACKAGE / 'CMakeLists.txt', cmake)
xml = (OLD / 'src/openarm_gripper_measurement/package.xml').read_text().replace('openarm_gripper_measurement', 'openarm_gripper_fullstroke').replace('<depend>std_srvs</depend>', '<depend>std_srvs</depend>\n  <depend>std_msgs</depend>')
write(PACKAGE / 'package.xml', xml)
write(HERE / 'run_endpoint.sh', '''#!/usr/bin/env bash
set -eo pipefail
task_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source /home/timesame/ros2_ws/install/setup.bash
source "$task_dir/install/setup.bash"
export ROS_DOMAIN_ID=82 ROS_LOCALHOST_ONLY=1 PYTHONDONTWRITEBYTECODE=1
exec flock -n "$task_dir/../left_arm_commissioning/can1-control.lock" /usr/bin/python3 "$task_dir/endpoint.py" "$@"
''')
print('Created isolated motor-8 fullstroke source; no hardware commands issued.')
