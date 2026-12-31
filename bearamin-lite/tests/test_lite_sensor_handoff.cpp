#include "../firmware/common/lite_sensor_handoff.h"
#include <cassert>
#include <thread>
struct Frame{uint32_t sequence=0,values[64]={};};
int main(){
 using namespace lite_sensor;Handoff<Frame> h;
 assert(!h.busy()&&!h.release()&&!h.fresh(0,100));
 assert(h.request(100)&&h.busy()&&!h.request(101)&&!h.release());
 h.readerData().sequence=7;h.complete(true,120);
 assert(h.state()==State::Ready&&h.observedUs()==100&&h.completedUs()==120);
 assert(h.result().sequence==7&&!h.request(130));
 assert(h.fresh(220,100)&&!h.fresh(221,100)&&!h.fresh(119,100));
 assert(h.release()&&h.request(300));h.complete(false,310);
 assert(h.state()==State::Failed&&!h.fresh(310,100)&&!h.request(400));
 assert(h.release());
 // Exercise the same single-reader/single-control release/acquire ownership
 // under actual concurrent execution; no torn payload or result overwrite.
 constexpr uint32_t count=20000;
 std::thread worker([&](){for(uint32_t n=1;n<=count;++n){
   while(h.state()!=State::Reading)std::this_thread::yield();
   auto &d=h.readerData();d.sequence=n;for(auto &v:d.values)v=n;
   h.complete(true,uint64_t(n)*100+10);
 }});
 for(uint32_t n=1;n<=count;++n){
   assert(h.request(uint64_t(n)*100));
   while(h.state()==State::Reading)std::this_thread::yield();
   assert(h.state()==State::Ready&&h.result().sequence==n);
   for(auto v:h.result().values)assert(v==n);
   assert(h.observedUs()==uint64_t(n)*100&&h.completedUs()==uint64_t(n)*100+10);
   assert(h.release());
 }
 worker.join();
}
