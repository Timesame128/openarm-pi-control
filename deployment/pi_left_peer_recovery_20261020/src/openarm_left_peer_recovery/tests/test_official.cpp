#include "../src/peer_profile.hpp"
#include <cstdlib>
#include <iostream>
using namespace openarm_left_peer_recovery;
void need(bool ok, const char* msg) { if (!ok) { std::cerr<<msg<<"\n"; std::exit(1); } }
int main(){
  need(peer_gains_match(PEER_KP,PEER_KD),"peer gains rejected");
  auto wrong=PEER_KP;wrong[3]=60;
  need(!peer_gains_match(wrong,PEER_KD),"old low gain accepted");
  need(handover_alpha(0)==0 && handover_alpha(2)==0 && handover_alpha(4)==1,"handover timing");
  for(double age=2;age<=4;age+=.01){
    double alpha=handover_alpha(age),ff=.3*alpha,q=.05;
    double wire=q-ff/PEER_KP[3];
    need(std::abs(PEER_KP[3]*(wire-q)+ff)<1e-12,"handover torque is not continuous");
    need(peer_request_within_session_budget(wire,q,0,1,ff),"zero-net handover rejected");
  }
  need(!peer_request_within_session_budget(3*DEG,0,0,1,0),"session budget removed");
  need(!peer_request_within_session_budget(0,0,0,1,NAN),"invalid gravity accepted");
}
