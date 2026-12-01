#include "../src/bounded_target.hpp"
#include "../src/peer_profile.hpp"
#include <cstdlib>
#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
using namespace openarm_left_peer_recovery;
using namespace openarm::damiao_motor;
void need(bool ok,const char* why){if(!ok){std::cerr<<why<<"\n";std::exit(1);}}
int replay(const char* path){
  std::ifstream input(path);need(bool(input),"replay CSV missing");
  std::string line;std::getline(input,line);std::replace(line.begin(),line.end(),',',' ');
  double anchor{},lower{},upper{};std::istringstream first(line);
  need(bool(first>>anchor>>lower>>upper),"invalid replay header");
  Motor motor(MotorType::DM4340,4,20);BoundedTarget guard;guard.reset(anchor);
  int recorded=0,synthetic=0;bool stopped=false;
  while(std::getline(input,line)){
    std::replace(line.begin(),line.end(),',',' ');std::istringstream row(line);
    double t,target,q,v,kp,kd,ff;int artificial;
    need(bool(row>>t>>target>>q>>v>>kp>>kd>>ff>>artificial),"invalid replay CSV");
    bool ok=guard.update(motor,target,q,v,kp,kd,ff,t,lower,upper);
    if(!ok){
      std::cerr<<"replay stopped at t="<<t<<" synthetic="<<artificial<<" reason="<<guard.reason()<<"\n";
      need(artificial && (std::string(guard.reason())=="bounded_output_no_progress" || std::string(guard.reason())=="high_effort_no_progress"),guard.reason());
      stopped=true;break;
    }
    if(artificial)++synthetic;else ++recorded;
    need(std::abs(guard.nominal())<=2.0+1e-10,"replay exceeded budget");
  }
  need(stopped && synthetic>=90,"stationary continuation was not safely bounded then stopped");
  std::cout<<"{\"recorded_rows_accepted\":"<<recorded<<",\"synthetic_stationary_rows_bounded\":"<<synthetic
           <<",\"peak_encoded_nominal_nm\":"<<guard.peak()<<",\"stopped_for_no_progress\":true,\"hardware_control\":false}\n";
  return 0;
}
int main(int argc,char** argv){
  if(argc==2)return replay(argv[1]);
  Motor motor(MotorType::DM4340,4,20);
  const double anchor=.06313420309758122;
  BoundedTarget exact;exact.reset(anchor);
  need(exact.update(motor,anchor,anchor,0,190,2.2,.269,.02,anchor-.01,anchor+.01),exact.reason());
  need(std::abs(BoundedTarget::encode(motor,exact.q(),190,2.2,.269,anchor,0).q-anchor)<1e-12,
       "unchanged encoder target lost a position code to floating point truncation");
  // Real SDK encoding: fixed gains/FF, bounded torque and quantized speed while feedback advances.
  BoundedTarget g;g.reset(anchor);
  std::vector<std::pair<double,double>> outputs{{0,anchor}};
  for(int i=1;i<=150;++i){
    double age=i*.02,q=anchor+age*.001;
    need(g.update(motor,anchor+.8*DEG,q,.001,190,2.2,.269,age,anchor-.01,anchor+.02),g.reason());
    auto e=BoundedTarget::encode(motor,g.q(),190,2.2,.269,q,.001);
    need(std::abs(e.nominal)<=2.0+1e-10,"encoded torque exceeds budget");
    auto before=CanPacketEncoder::create_mit_control_command(motor,{190,2.2,anchor+.8*DEG,0,.269}).data;
    auto after=CanPacketEncoder::create_mit_control_command(motor,{190,2.2,g.q(),0,.269}).data;
    for(size_t j=2;j<8;++j)need(before[j]==after[j],"governor changed gains/velocity/feedforward");
    for(const auto& old:outputs)
      need(std::abs(e.q-old.second)<=BoundedTarget::SPEED*(age-old.first)+2*BoundedTarget::QUANTUM+1e-10,"encoded speed exceeded");
    outputs.push_back({age,e.q});
  }
  need(g.limited_count()>0 && g.peak()>1.2,"saturation path not exercised");
  // Even when the full 0.5 degree target is below the candidate budget,
  // high effort with no measurable progress still stops within two seconds.
  BoundedTarget unsaturated;unsaturated.reset(anchor);bool stopped_unsaturated=false;
  for(int i=1;i<=170;++i){
    if(!unsaturated.update(motor,anchor+.5*DEG,anchor,0,190,2.2,.269,i*.02,anchor-.02,anchor+.02)){
      need(std::string(unsaturated.reason())=="high_effort_no_progress",unsaturated.reason());
      stopped_unsaturated=true;break;
    }
  }
  need(stopped_unsaturated,"unsaturated high-effort stall was not stopped");
  // A stationary joint still stops after a bounded interval, for either direction.
  for(double sign:{-1.,1.}){
    BoundedTarget stalled;stalled.reset(anchor);bool stopped=false;
    for(int i=1;i<=120;++i){
      if(!stalled.update(motor,anchor+sign*.7*DEG,anchor,0,190,2.2,.269,i*.02,anchor-.02,anchor+.02)){
        need(std::string(stalled.reason())=="bounded_output_no_progress" || std::string(stalled.reason())=="high_effort_no_progress",stalled.reason());
        need(i*.02>=2.,"premature abort on first saturation");stopped=true;break;
      }
      need(std::abs(stalled.nominal())<=2.0+1e-10,"stationary output exceeds budget");
    }
    need(stopped,"stationary joint never stopped");
  }
  BoundedTarget invalid;invalid.reset(anchor);
  need(!invalid.update(motor,anchor,anchor,0,190,2.2,NAN,.02,anchor-.02,anchor+.02),"NaN accepted");
  invalid.reset(anchor);
  need(!invalid.update(motor,anchor,anchor,0,0,0,3,.02,anchor-.02,anchor+.02),"uncontrollable FF accepted");
  invalid.reset(anchor);
  need(!invalid.update(motor,anchor,anchor,0,190,2.2,0,.2,anchor-.02,anchor+.02),"stale timing accepted");
  invalid.reset(anchor);
  need(!invalid.update(motor,anchor,anchor-.1,0,190,2.2,0,.02,anchor,anchor),"empty feasible interval accepted");
  // Cancelling FF is temporary. At the end, the configured gravity support remains.
  need(cancellation_bias_weight(4)==1 && cancellation_bias_weight(8)==0,"permanent cancellation remains");
  double previous=0.;
  for(int i=0;i<=800;++i){
    double age=i*.01;
    double net=.269*(handover_alpha(age)-cancellation_bias_weight(age));
    need(net>=-1e-12 && net<=.269+1e-12,"gravity release overshoot");
    if(i)need(std::abs(net-previous)<.0011,"gravity release discontinuity");
    previous=net;
  }
  need(std::abs(previous-.269)<1e-12,"gravity support cancelled at end");
}
