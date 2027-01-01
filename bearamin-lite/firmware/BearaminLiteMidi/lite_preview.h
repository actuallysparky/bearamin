#pragma once
#include "lite_contract.h"
namespace lite {
// A lease follows fresh source sequences, never a rounded millisecond timer.
// Legacy clients requesting 5 Hz receive the same fixed 15 Hz source cadence.
struct PreviewLease {
  uint32_t until=0,lastSequence=0;bool enabled=false,seen=false;
  static bool supported(double hz){return hz==0||hz==5||hz==15;}
  void subscribe(double hz,uint32_t now){enabled=hz!=0;until=now+300000;if(!enabled)seen=false;}
  bool active(uint32_t now)const{return enabled&&int32_t(until-now)>0;}
  bool due(uint32_t now,uint32_t seq,bool fresh)const{return active(now)&&fresh&&(!seen||seq!=lastSequence);}
  void mark(uint32_t seq){lastSequence=seq;seen=true;}
};
inline bool performanceEnabled(bool updating, bool commissioning) {
  return !updating && !commissioning;
}

// Common USB/BLE policy: finish a started SysEx, then safety/gesture/axes,
// then begin another reply. Backpressure retains events and only latest axes.
template<class Endpoint,class SendPart,class SendEvent>
void transmit(Endpoint&e,const Settings&config,bool axesDue,unsigned budget,SendPart part,SendEvent event){
  if(!e.ready)return;
  if(e.offset){for(unsigned i=0;i<budget&&e.length;++i)if(!part())return;if(e.length)return;}
  auto send=[&](Event v){if(event(v))return true;++e.txFailures;return false;};
  if(e.panic){
    if(!e.panicMask){e.panicMask=1u<<(e.channel-1);e.panicCc[e.channel-1]=e.presenceCc;}
    for(int ch=0;ch<16;++ch)if(e.panicMask&(1u<<ch)){
      if(!send({uint8_t(0xb0|ch),123,0}))return;
      if(!send({uint8_t(0xb0|ch),e.panicCc[ch],0}))return;
      e.panicMask&=~(1u<<ch);
    }
    e.panic=false;
  }
  for(int i=0;i<8&&e.events.front();++i){if(!send(*e.events.front()))return;e.events.pop();}
  if(e.events.size())return;
  const int cc[]={config.ccX,config.ccY,config.ccZ};
  if(axesDue)for(int i=0;i<3;++i)if(e.axes[i]!=e.sent[i]){
    if(!send({uint8_t(0xb0|(config.channel-1)),uint8_t(cc[i]),e.axes[i]}))return;
    e.sent[i]=e.axes[i];
  }
  if(e.replyIsPreview)for(int i=0;i<3;++i)if(e.axes[i]!=e.sent[i])return;
  for(unsigned i=0;i<budget&&e.length;++i)if(!part())return;
}
} // namespace lite
