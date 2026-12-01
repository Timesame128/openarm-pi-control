#pragma once
#include <openarm/damiao_motor/dm_motor_control.hpp>
#include <algorithm>
#include <cmath>
#include <deque>
#include <stdexcept>
namespace openarm_left_peer_recovery {
// J4 DM4340 only. Uses the installed SDK's real encoder; no CAN I/O.
class BoundedTarget {
 public:
  static constexpr double BUDGET=2.0, QUANTUM=25./65535., SPEED=.25*0.017453292519943295;
  struct Encoded {int code; double q,kp,kd,v,ff,nominal;};
  static Encoded encode(const openarm::damiao_motor::Motor& motor,double q,double kp,double kd,
                        double ff,double feedback_q,double feedback_v) {
    using namespace openarm::damiao_motor;
    if(motor.get_motor_type()!=MotorType::DM4340)throw std::runtime_error("J4 encoder type mismatch");
    const auto b=CanPacketEncoder::create_mit_control_command(motor,{kp,kd,q,0.,ff}).data;
    if(b.size()!=8)throw std::runtime_error("Invalid MIT packet");
    Encoded e{};e.code=(b[0]<<8)|b[1];e.q=e.code*QUANTUM-12.5;
    e.kp=(((b[3]&15)<<8)|b[4])*500./4095.;
    e.kd=((b[5]<<4)|(b[6]>>4))*5./4095.;
    e.v=((b[2]<<4)|(b[3]>>4))*20./4095.-10.;
    e.ff=(((b[6]&15)<<8)|b[7])*56./4095.-28.;
    e.nominal=e.kp*(e.q-feedback_q)+e.kd*(e.v-feedback_v)+e.ff;
    return e;
  }
  void reset(double anchor) {
    history_.clear();history_.push_back({0.,anchor});last_age_=0.;
    progress_age_=0.;progress_q_=anchor;direction_=0;limited_count_=0;peak_=0.;reason_="none";
  }
  bool update(const openarm::damiao_motor::Motor& motor,double target,double feedback_q,double feedback_v,
              double kp,double kd,double ff,double age,double lower,double upper) {
    for(double v:{target,feedback_q,feedback_v,kp,kd,ff,age,lower,upper})
      if(!std::isfinite(v))return fail("nonfinite_input");
    if(history_.empty() || age<=last_age_ || age-last_age_>.1 || lower>upper || lower< -12.5 || upper>12.5 ||
        std::abs(feedback_q)>12.5 || std::abs(feedback_v)>10 || kp<0 || kp>190 || kd<0 || kd>2.2 || std::abs(ff)>3.)
      return fail("invalid_input_or_timing");
    const double clipped=std::clamp(target,lower,upper);
    const int nearest=std::clamp(static_cast<int>(std::llround((clipped+12.5)/QUANTUM)),0,65535);
    const double canonical=std::clamp((nearest+.25)*QUANTUM-12.5,lower,upper);
    const auto wanted=encode(motor,canonical,kp,kd,ff,feedback_q,feedback_v);
    double low=lower,high=upper;
    const double base=wanted.kd*(wanted.v-feedback_v)+wanted.ff;
    if(wanted.kp>0){
      low=std::max(low,feedback_q+(-BUDGET-base)/wanted.kp);
      high=std::min(high,feedback_q+(BUDGET-base)/wanted.kp);
    }else if(std::abs(base)>BUDGET)return fail("uncontrollable_feedforward_or_damping");
    // Same quantized speed allowance as the bus audit, checked against every prior output.
    for(const auto& row:history_){
      const double allowance=SPEED*(age-row.first)+2*QUANTUM;
      low=std::max(low,row.second-allowance);high=std::min(high,row.second+allowance);
    }
    if(low>high)return fail("no_safe_torque_speed_position_intersection");
    const int lo=std::max(0,static_cast<int>(std::ceil((low+12.5)/QUANTUM-1e-8)));
    const int hi=std::min(65535,static_cast<int>(std::floor((high+12.5)/QUANTUM+1e-8)));
    if(lo>hi)return fail("no_safe_torque_speed_position_intersection");
    const int code=std::clamp(wanted.code,lo,hi);
    // Use an interior point so floating point round-off cannot change the encoder cell.
    const double input=std::clamp((code+.25)*QUANTUM-12.5,lower,upper);
    const auto actual=encode(motor,input,kp,kd,ff,feedback_q,feedback_v);
    if(actual.code<lo || actual.code>hi || std::abs(actual.nominal)>BUDGET+1e-10)
      return fail("encoded_budget_verification_failed");
    const bool limited=std::abs(wanted.nominal)>BUDGET;
    if(limited || (std::abs(actual.nominal)>=1.35 && std::abs(target-feedback_q)>=2*QUANTUM)){
      if(limited)++limited_count_;
      const int direction=actual.nominal>0?1:-1;
      if(direction_!=direction || direction*(feedback_q-progress_q_)>=2*QUANTUM-1e-12){
        direction_=direction;progress_q_=feedback_q;progress_age_=age;
      }
      if(age-progress_age_>2.)return fail(limited?"bounded_output_no_progress":"high_effort_no_progress");
    }else{direction_=0;progress_q_=feedback_q;progress_age_=age;}
    q_=input;nominal_=actual.nominal;peak_=std::max(peak_,std::abs(nominal_));
    history_.push_back({age,actual.q});last_age_=age;reason_="none";return true;
  }
  double q()const{return q_;} double nominal()const{return nominal_;}
  double peak()const{return peak_;} size_t limited_count()const{return limited_count_;}
  const char* reason()const{return reason_;}
 private:
  bool fail(const char* reason){reason_=reason;return false;}
  std::deque<std::pair<double,double>> history_;
  double last_age_=0.,progress_age_=0.,progress_q_=0.,q_=0.,nominal_=0.,peak_=0.;
  int direction_=0;size_t limited_count_=0;const char* reason_="none";
};
}
