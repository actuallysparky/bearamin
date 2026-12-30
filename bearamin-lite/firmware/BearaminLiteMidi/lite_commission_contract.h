#pragma once
#include <cstdint>

namespace lite_commission {
// Version the commissioning procedure, not the firmware release. An app-only
// upgrade retains this NVS value; an erased/full factory image does not.
constexpr uint32_t kPassMarker = 0x42430101;
constexpr uint16_t kLow = 410, kHigh = 3685;
constexpr uint32_t kDwellMs = 70;
constexpr uint32_t kFrameGapMs = 250;
constexpr uint32_t kFrameWindowMs = 2000;

enum class Phase : uint8_t { Automatic, Red, Green, Blue, Range, Slew, Save, Check, Ready, Failed };
enum class Failure : uint8_t { None, Storage, Dac, Sensor, Imu };
inline const char* name(Phase p) {
 switch(p) {
 case Phase::Automatic:return "automatic"; case Phase::Red:return "red";
 case Phase::Green:return "green"; case Phase::Blue:return "blue";
 case Phase::Range:return "range"; case Phase::Slew:return "slew";
 case Phase::Save:return "save"; case Phase::Check:return "check";
 case Phase::Ready:return "passed"; case Phase::Failed:return "failed";
 }
 return "invalid";
}
inline const char* name(Failure f) {
 switch(f) {
 case Failure::None:return "none"; case Failure::Storage:return "storage";
 case Failure::Dac:return "dac"; case Failure::Sensor:return "sensor";
 case Failure::Imu:return "imu";
 }
 return "invalid";
}
inline bool passedMarker(uint32_t marker){return marker==kPassMarker;}
// QMI8658 CTRL2.aFS bits 6:4: 000/001/010/011 map to 2/4/8/16 g.
// Reject reserved encodings instead of silently widening the acceptance band.
inline uint8_t accelerationFullScale(uint8_t ctrl2){
 const uint8_t fs=(ctrl2>>4)&7u;
 return fs<4?static_cast<uint8_t>(2u<<fs):0;
}
inline float accelerationSquared(uint8_t ctrl2,int16_t x,int16_t y,int16_t z){
 const float scale=float(accelerationFullScale(ctrl2))/32768.0f;
 const float gx=float(x)*scale,gy=float(y)*scale,gz=float(z)*scale;
 return gx*gx+gy*gy+gz*gz;
}
inline bool plausibleGravity(uint8_t ctrl2,int16_t x,int16_t y,int16_t z){
 if(!accelerationFullScale(ctrl2))return false;
 const float g2=accelerationSquared(ctrl2,x,y,z);
 return g2>=0.65f*0.65f&&g2<=1.35f*1.35f;
}


struct Sweep {
 enum class Stage : uint8_t { Bottom, Up, Down, Done };
 Stage stage=Stage::Bottom;
 uint8_t seen=0;
 uint32_t since=0;
 bool dwelling=false;
 static uint8_t band(uint16_t raw){return raw>=4095?7:static_cast<uint8_t>(raw/512);}
 bool dwell(bool at, uint32_t now){
  if(!at){dwelling=false;return false;}
  if(!dwelling){since=now;dwelling=true;return false;}
  return uint32_t(now-since)>=kDwellMs;
 }
 bool sample(uint16_t raw,uint32_t now){
  if(stage==Stage::Done)return true;
  if(stage==Stage::Bottom){
   if(dwell(raw<=kLow,now)){stage=Stage::Up;seen=1;dwelling=false;}
   return false;
  }
  // Require evidence in every intermediate ADC band, not merely two endpoints.
  // A missed band needs a slower sweep; returning to the starting end resets it.
  seen|=uint8_t(1u<<band(raw));
  if(stage==Stage::Up){
   if(dwell(raw>=kHigh,now)&&seen==255){stage=Stage::Down;seen=128;dwelling=false;}
   else if(raw<=kLow){seen=1;dwelling=false;}
   return false;
  }
  if(dwell(raw<=kLow,now)&&seen==255){stage=Stage::Done;return true;}
  if(raw>=kHigh){seen=128;dwelling=false;}
  return false;
 }
};

// Screen-space directional cue; the active half alone identifies the knob.
// Bottom and Down point downward; Up points upward. No change to the sweep.
inline uint8_t knobArrowRow(Phase phase,Sweep::Stage stage,uint8_t y){
 if((phase!=Phase::Range&&phase!=Phase::Slew)||stage==Sweep::Stage::Done||y>=8)return 0;
 const uint8_t row=stage==Sweep::Stage::Up?y:7-y;
 // Six-pixel shaft and unmistakable three-pixel arrowhead, centered
 // inside each half; right glyph mirrors horizontally for equal margins.
 if(row==0||row==7)return 0;
 if(row==2)return phase==Phase::Range?0x07:0xE0;
 return phase==Phase::Range?0x02:0x40;
}

struct Frames {
 uint32_t start=0,last=0,count=0;
 bool gap=false;
 void begin(uint32_t now){start=last=now;count=0;gap=false;}
 void frame(uint32_t now){if(uint32_t(now-last)>kFrameGapMs)gap=true;last=now;++count;}
 bool elapsed(uint32_t now)const{return uint32_t(now-start)>=kFrameWindowMs;}
 bool healthy(uint32_t now)const {
  const uint32_t duration=uint32_t(now-start);
  return duration>=kFrameWindowMs&&duration<3000&&!gap&&uint32_t(now-last)<=kFrameGapMs&&
         uint64_t(count)*1000>=uint64_t(duration)*12&&uint64_t(count)*1000<=uint64_t(duration)*18;
 }
};

// The only transition into Save is after both physical control sweeps.
struct Sequence {
 Phase phase=Phase::Automatic;
 Failure failure=Failure::None;
 Sweep sweep;
 uint32_t since=0;
 void begin(uint32_t now,uint32_t marker){since=now;phase=passedMarker(marker)?Phase::Ready:Phase::Automatic;failure=Failure::None;sweep={};}
 void fail(Failure f){failure=f;phase=Phase::Failed;}
 void automatic(uint32_t now){if(phase==Phase::Automatic){phase=Phase::Red;since=now;}}
 void tick(uint32_t now,uint16_t raw){
  if(phase==Phase::Red||phase==Phase::Green||phase==Phase::Blue){
   if(uint32_t(now-since)>=700){phase=phase==Phase::Red?Phase::Green:phase==Phase::Green?Phase::Blue:Phase::Range;since=now;}
  }else if(phase==Phase::Range||phase==Phase::Slew){
   if(sweep.sample(raw,now)){phase=phase==Phase::Range?Phase::Slew:Phase::Save;sweep={};since=now;}
  }else if(phase==Phase::Check&&uint32_t(now-since)>=1500){phase=Phase::Ready;since=now;}
 }
 void saved(uint32_t now,bool verified){if(phase==Phase::Save){if(verified){phase=Phase::Check;since=now;}else fail(Failure::Storage);}}
 bool active()const{return phase!=Phase::Ready;}
};
}
