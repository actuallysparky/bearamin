#include "../firmware/common/lite_cv_schedule.h"
#include <cassert>
#include <cstdio>
#include <vector>
struct Result{unsigned count;uint32_t missed;std::vector<uint64_t> times;};
// Deterministic scheduler workload, not a measurement of hardware timing.
Result simulate(bool priority){
 lite_schedule::Periodic cv(4000),display(33333),imu(20000);
 uint64_t now=0;std::vector<uint64_t> times;
 auto service=[&](){if(now<1000000&&cv.due(now)){times.push_back(now);now+=600;}};
 while(now<1000000){
  if(priority)service();
  if(imu.due(now))now+=3200;
  now+=200;
  service();
  if(display.due(now))now+=2200;
  if(priority)service();
  now+=400;
  if(priority)service();
  now+=1000;
 }
 return {unsigned(times.size()),cv.missed(),times};
}
int main(){
 const auto before=simulate(false),after=simulate(true);
 assert(after.count>before.count&&after.missed<before.missed);
 assert(after.count<=250);
 for(size_t i=1;i<after.times.size();++i)assert(after.times[i]-after.times[i-1]>=600);
 std::printf("Simulated deadline checkpoints: %u -> %u services; missed %u -> %u (not device evidence)\n",before.count,after.count,before.missed,after.missed);
}
