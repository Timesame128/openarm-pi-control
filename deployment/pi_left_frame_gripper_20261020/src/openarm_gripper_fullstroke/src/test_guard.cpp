#include "stroke_guard.hpp"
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
  require(bounded_kp(0,-1)==0);
  require(bounded_kp(std::numeric_limits<double>::quiet_NaN(),1)==0);
}
