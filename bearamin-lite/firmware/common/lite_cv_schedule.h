#pragma once
#include <cstdint>
#include <algorithm>
namespace lite_schedule {
// Fixed-phase deadlines; at most one service per poll, never a catch-up burst.
class Periodic {
 public:
  explicit Periodic(uint64_t periodUs):period_(periodUs){}
  bool due(uint64_t now){
    if(!running_){running_=true;next_=now+period_;return true;}
    if(now<next_)return false;
    const uint64_t skipped=(now-next_)/period_;
    missed_+=std::min<uint64_t>(skipped,UINT32_MAX-missed_);
    next_+=(skipped+1)*period_;
    return true;
  }
  void pause(){running_=false;}
  uint32_t missed()const{return missed_;}
 private:
  uint64_t period_,next_=0;uint32_t missed_=0;bool running_=false;
};
} // namespace lite_schedule
