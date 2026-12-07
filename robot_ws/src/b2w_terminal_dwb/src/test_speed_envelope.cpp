#include "motion_envelope.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
using namespace b2w_terminal_dwb;
int main(){
 assert(std::abs(bodySpeedCap(2.)-.30)<1e-9);
 assert(std::abs(bodySpeedCap(.6)-.05)<1e-9);
 assert(std::abs(bodySpeedCap(.9)-.175)<1e-9);
 assert(std::abs(bodySpeedCap(1.2)-.3)<1e-9);
 assert(std::abs(rolloutHorizon(2.)-1./.3)<1e-9);
 double old=.05;
 for(int i=1;i<=200;++i){double d=i*.01,c=bodySpeedCap(d);assert(c>=old-1e-9 && c<=.3);old=c;}
 std::cout<<"Cruise .30, continuous approach and 1m lookahead PASS\n";
}
