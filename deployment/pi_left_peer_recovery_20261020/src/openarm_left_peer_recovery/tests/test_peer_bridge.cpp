#include "../src/peer_j4_bridge.hpp"
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <cstdlib>
using namespace openarm_left_peer_recovery;
void need(bool b,const char* s){if(!b){std::cerr<<s<<"\n";std::exit(1);}}
int main(int argc,char** argv){
  need(argc==2,"Need original peer golden vectors");std::ifstream input(argv[1]);need(bool(input),"Missing golden vectors");
  PeerJ4Bridge bridge;std::string row;int cases=0,matched=0;
  while(std::getline(input,row)){
    std::replace(row.begin(),row.end(),',',' ');std::istringstream line(row);char type;line>>type;
    if(type=='C'){
      double a,c,g,f;need(bool(line>>a>>c>>g>>f),"Invalid case header");bridge.reset(a,c,g,f,0);++cases;
    }else{
      double t,d,a,g,f,m,q_expected,ff_expected,trim_expected;
      need(bool(line>>t>>d>>a>>g>>f>>m>>q_expected>>ff_expected>>trim_expected),"Invalid golden row");
      need(bridge.update(d,a,g,f,t,m!=0),"Peer bridge update rejected");
      if(std::abs(bridge.q()-q_expected)>1e-10 || std::abs(bridge.ff()-ff_expected)>1e-10 || std::abs(bridge.trim()-trim_expected)>1e-10){
        std::cerr<<"Peer mismatch case="<<cases<<" t="<<t<<" q_diff="<<bridge.q()-q_expected
                 <<" ff_diff="<<bridge.ff()-ff_expected<<" trim_diff="<<bridge.trim()-trim_expected<<"\n";return 1;
      }
      ++matched;
    }
  }
  need(cases==5 && matched==2500,"Incomplete peer parity coverage");
  need(!bridge.update(NAN,0,0,0,10.02,false),"NaN accepted");
  need(!bridge.update(0,0,0,0,10.2,false),"Stale interval accepted");
  std::cout<<"{\"peer_cases\":"<<cases<<",\"rows_matching_original_python\":"<<matched<<",\"hardware_control\":false}\n";
}
