#pragma once
#include <atomic>
#include <cstdint>
namespace lite_sensor {
enum class State : uint8_t { Idle, Reading, Ready, Failed };
// One request, one immutable result. The control task alone requests/releases;
// the reader task alone completes. Release/acquire publishes data + timestamps.
// No queue backlog, overwrite, allocation, or cross-task instrument state.
template<class Data> class Handoff {
 public:
  State state() const { return state_.load(std::memory_order_acquire); }
  bool busy() const { return state()==State::Reading; }
  bool request(uint64_t observedUs) {
    if(state()!=State::Idle)return false;
    observedUs_=observedUs;
    state_.store(State::Reading,std::memory_order_release);return true;
  }
  Data& readerData(){return data_;}
  void complete(bool ok,uint64_t completedUs){
    completedUs_=completedUs;
    state_.store(ok?State::Ready:State::Failed,std::memory_order_release);
  }
  const Data& result()const{return data_;}
  uint64_t observedUs()const{return observedUs_;}
  uint64_t completedUs()const{return completedUs_;}
  bool fresh(uint64_t now,uint64_t maximumAge)const{
    return state()==State::Ready&&now>=completedUs_&&now-completedUs_<=maximumAge;
  }
  bool release(){
    const auto s=state();if(s!=State::Ready&&s!=State::Failed)return false;
    state_.store(State::Idle,std::memory_order_release);return true;
  }
 private:
  std::atomic<State> state_{State::Idle};
  Data data_{};uint64_t observedUs_=0,completedUs_=0;
};
} // namespace lite_sensor
