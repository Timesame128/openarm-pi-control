#pragma once
#include "motion_limits.hpp"
namespace openarm_left_peer_recovery {
// Seven peer arm gains; gripper remains the previously verified MIT hold, not peer POS_FORCE.
constexpr Pose PEER_KP{230,230,190,190,30,30,30,5};
constexpr Pose PEER_KD{2.7,2.7,2.2,2.2,1.5,1.5,1.5,0.1};
inline bool peer_gains_match(const Pose& kp, const Pose& kd) {
  for (size_t i=0; i<8; ++i)
    if (!std::isfinite(kp[i]) || !std::isfinite(kd[i]) ||
        std::abs(kp[i]-PEER_KP[i])>1e-12 || std::abs(kd[i]-PEER_KD[i])>1e-12) return false;
  return true;
}
inline double handover_alpha(double age) {
  const double x=std::clamp((age-2.)/2.,0.,1.);
  return x*x*(3.-2.*x);
}
inline double cancellation_bias_weight(double age) {
  const double x=std::clamp((age-4.)/4.,0.,1.);
  return handover_alpha(age)*(1.-x*x*(3.-2.*x));
}
inline bool peer_request_within_session_budget(double target,double position,double velocity,double ramp,double ff) {
  return std::isfinite(target)&&std::isfinite(position)&&std::isfinite(velocity)&&
      std::isfinite(ramp)&&std::isfinite(ff)&&ramp>=0&&ramp<=1&&
      std::abs(ramp*(PEER_KP[3]*(target-position)-PEER_KD[3]*velocity)+ff)<=2.0;
}
}
