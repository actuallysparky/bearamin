#pragma once
#include <cstddef>
#include <cstdint>
namespace lite_ble {
struct Slice {size_t consumed=0,length=0;};
// BLE-MIDI 1.0 section8: continuation starts directly after the header;
// timestampLow precedes F0 and F7, never an ordinary continuation data byte.
inline Slice sysexSlice(const uint8_t*wire,size_t remaining,uint16_t mtu,uint16_t timestamp,uint8_t*packet,size_t capacity){
  if(!wire||!packet||!remaining||mtu<23||capacity<3)return {};
  size_t limit=mtu-3;if(limit>capacity)limit=capacity;if(limit>244)limit=244;
  Slice out;packet[out.length++]=uint8_t(0x80|((timestamp>>7)&63));
  if(wire[0]==0xf0){if(out.length+2>limit)return {};packet[out.length++]=uint8_t(0x80|(timestamp&127));}
  while(out.consumed<remaining){
    const uint8_t byte=wire[out.consumed];
    if((byte&128)&&byte!=0xf7&&!(byte==0xf0&&out.consumed==0))return {};
    const size_t needed=byte==0xf7?2:1;
    if(out.length+needed>limit)break;
    if(byte==0xf7)packet[out.length++]=uint8_t(0x80|(timestamp&127));
    packet[out.length++]=byte;++out.consumed;
    if(byte==0xf7)break;
  }
  return out.consumed?out:Slice{};
}
class SysExReceiver {
  bool active_=false;
  template<class Sink> bool reject(Sink &sink){active_=false;++rejected;sink(uint8_t(0x80));return false;}
 public:
  uint32_t rejected=0;
  void reset(){active_=false;}
  bool active()const{return active_;}
  // Channel messages are intentionally ignored by the settings-only input.
  // Real-time bytes may interrupt SysEx and leave its assembly intact.
  template<class Sink> bool packet(const uint8_t*bytes,size_t length,Sink sink){
    if(!bytes||length<2||(bytes[0]&0xc0)!=0x80)return reject(sink);
    size_t at=1;
    if(!(bytes[at]&128)&&!active_)return reject(sink);
    while(at<length){
      if(!(bytes[at]&128)){
        const uint8_t data=bytes[at++];
        if(active_&&sink(data))return true;
        continue;
      }
      // Any status, including real-time and EOX, has a timestamp prefix.
      ++at;
      if(at==length)return reject(sink);
      const uint8_t status=bytes[at++];
      if(!(status&128))return reject(sink);
      if(status==0xf0){active_=true;sink(status);}
      else if(status==0xf7){
        if(!active_)return reject(sink);
        active_=false;if(sink(status))return true;
      }else if(status>=0xf8){sink(status);}
      else{active_=false;sink(status);}
    }
    return false;
  }
};
} // namespace lite_ble
