#include "../firmware/BearaminLiteMidi/lite_commission_contract.h"
#include <cassert>
#include <cstdio>
using namespace lite_commission;
static void hold(Sequence& s,uint16_t value,uint32_t& t){
 for(int i=0;i<10;++i){s.tick(t,value);t+=10;}
}
static void travel(Sequence& s,uint32_t& t){
 hold(s,0,t);
 for(int k=1;k<8;++k)hold(s,uint16_t(k*512+100),t);
 hold(s,4095,t);
 for(int k=6;k>0;--k)hold(s,uint16_t(k*512+100),t);
 hold(s,0,t);
}
static void rgb(Sequence& s,uint32_t& t){
 s.automatic(t);assert(s.phase==Phase::Red);t+=700;s.tick(t,0);assert(s.phase==Phase::Green);
 t+=700;s.tick(t,0);assert(s.phase==Phase::Blue);t+=700;s.tick(t,0);assert(s.phase==Phase::Range);
}
int main(){
 // Direction follows the three physical stages, and all pixels stay on
 // the active knob's half. Glyphs have a symmetric three-pixel head.
 for(uint8_t y=0;y<8;++y){
  const auto l=knobArrowRow(Phase::Range,Sweep::Stage::Up,y);
  const auto r=knobArrowRow(Phase::Slew,Sweep::Stage::Up,y);
  assert(!(l&0xf0)&&!(r&0x0f));
  assert(knobArrowRow(Phase::Range,Sweep::Stage::Bottom,y)==knobArrowRow(Phase::Range,Sweep::Stage::Up,7-y));
  assert(knobArrowRow(Phase::Slew,Sweep::Stage::Down,y)==knobArrowRow(Phase::Slew,Sweep::Stage::Up,7-y));
  assert(knobArrowRow(Phase::Check,Sweep::Stage::Up,y)==0);
 }
 assert(knobArrowRow(Phase::Range,Sweep::Stage::Up,2)==7);
 assert(knobArrowRow(Phase::Slew,Sweep::Stage::Up,2)==0xe0);
 assert(knobArrowRow(Phase::Range,Sweep::Stage::Down,5)==7);

 // A healthy stationary device configured to 0x2c reads 4096 LSB at 1g.
 static_assert(sizeof(int16_t)==2);
 assert(accelerationFullScale(0x2c)==8);
 assert(plausibleGravity(0x2c,0,0,4096));
 assert(plausibleGravity(0x2c,-4096,0,0));
 assert(plausibleGravity(0x2c,2365,2365,2365));
 assert(!plausibleGravity(0x2c,0,0,0));
 assert(!plausibleGravity(0x2c,0,0,8192));
 assert(!plausibleGravity(0x2c,0,0,2000));
 assert(!plausibleGravity(0x4c,0,0,4096));
 for(uint8_t fs=0;fs<4;++fs){
  const uint8_t reg=(fs<<4)|0xc;
  assert(plausibleGravity(reg,0,0,32768/accelerationFullScale(reg)));
 }

 Sequence s;uint32_t t=100;s.begin(t,0);assert(s.active());s.saved(t,true);assert(s.phase==Phase::Automatic);rgb(s,t);s.saved(t,true);assert(s.phase==Phase::Range);
 // No endpoint-only, fixed, or skipped band can complete the first knob.
 hold(s,4095,t);hold(s,0,t);hold(s,4095,t);hold(s,0,t);assert(s.phase==Phase::Range);
 travel(s,t);assert(s.phase==Phase::Slew);travel(s,t);assert(s.phase==Phase::Save);
 s.saved(t,true);assert(s.phase==Phase::Check&&s.active());s.tick(t+1499,0);assert(s.active());s.tick(t+1500,0);assert(!s.active());
 s.begin(t,kPassMarker);assert(!s.active());
 s.begin(t,kPassMarker-1);assert(s.active());
 // Restart from scratch after interruption, failure, or unsuccessful storage.
 rgb(s,t);travel(s,t);assert(s.phase==Phase::Slew);s.begin(t,0);assert(s.phase==Phase::Automatic);
 rgb(s,t);travel(s,t);travel(s,t);s.saved(t,false);assert(s.phase==Phase::Failed&&s.failure==Failure::Storage);
 s.begin(t,0);assert(s.phase==Phase::Automatic);s.fail(Failure::Sensor);s.automatic(t);assert(s.phase==Phase::Failed);
 Frames f;f.begin(100);for(unsigned i=1;i<=30;++i)f.frame(100+i*66);
 assert(f.healthy(2100));f.begin(100);for(unsigned i=1;i<=10;++i)f.frame(100+i*200);assert(!f.healthy(2100));
 f.begin(100);for(unsigned i=1;i<=30;++i)f.frame(100+i*33);assert(!f.healthy(2100));
 f.begin(UINT32_MAX-1000u);for(unsigned i=1;i<=30;++i)f.frame(UINT32_MAX-1000u+i*66);assert(f.healthy(999));
 puts("Lite commissioning contract passed");
}
