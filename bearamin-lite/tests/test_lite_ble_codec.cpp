#define LITE_BLE_SYSEX_FIX_EXPERIMENT 1
#include "../firmware/BearaminLiteMidi/lite_contract.h"
#include <cassert>
#include <string>
#include <vector>

// Independent, strict SysEx-only reference for specification section8.
// It does not call the production receiver or strip a fixed two-byte prefix.
void reference(const uint8_t*p,size_t n,bool &active,std::vector<uint8_t>&wire){
  assert(n>=2&&(p[0]&0xc0)==0x80);size_t at=1;
  if(!active){assert(p[at++]&128);assert(at<n&&p[at]==0xf0);active=true;wire.push_back(p[at++]);}
  else if(p[at]&128){assert(at+1<n&&p[at+1]==0xf7);}
  while(at<n){
    if(p[at]&128){assert(at+1<n&&p[at+1]==0xf7);wire.push_back(0xf7);active=false;at+=2;assert(at==n);}
    else{assert(active);wire.push_back(p[at++]);}
  }
}
int main(){
  for(uint16_t mtu:{uint16_t(23),uint16_t(64),uint16_t(185),uint16_t(247)})
  for(uint16_t timestamp:{uint16_t(0),uint16_t(112),uint16_t(120),uint16_t(8191)})
  for(size_t size:{size_t(1),size_t(12),size_t(17),size_t(128),size_t(511),size_t(4096)}){
    std::string text(size,'a');text.back()=char(0xc3);
    uint8_t encoded[lite::kMaxWire],packet[244];const size_t length=lite::encode(text.data(),text.size(),encoded,sizeof(encoded));assert(length);
    size_t offset=0;bool active=false,complete=false;std::vector<uint8_t> referenceWire;
    lite_ble::SysExReceiver receiver;lite::Decoder decoder;
    while(offset<length){
      const auto slice=lite::bleSlice(encoded+offset,length-offset,mtu,timestamp,packet,sizeof(packet));
      assert(slice.consumed&&slice.length<=size_t(mtu-3)&&slice.length<=sizeof(packet));
      reference(packet,slice.length,active,referenceWire);
      complete|=receiver.packet(packet,slice.length,[&](uint8_t byte){return decoder.feed(byte,100);});
      offset+=slice.consumed;
    }
    assert(!active&&!receiver.active()&&complete&&receiver.rejected==0);
    assert(referenceWire==std::vector<uint8_t>(encoded,encoded+length));
    assert(std::string(decoder.json,text.size())==text);
  }
  // Literal standards-shaped continuation preserves its very first data byte.
  {
    lite_ble::SysExReceiver receiver;std::vector<uint8_t> bytes;
    auto sink=[&](uint8_t byte){bytes.push_back(byte);return byte==0xf7;};
    const uint8_t start[]={0x80,0x80,0xf0,0x7d,0x42};
    const uint8_t middle[]={0x80,0x41,0x01,0x00};
    const uint8_t realTime[]={0x80,0xf0,0xf8,0x01};
    const uint8_t end[]={0x80,0x02,0xff,0xf7};
    assert(!receiver.packet(start,sizeof(start),sink));
    assert(!receiver.packet(middle,sizeof(middle),sink));
    assert(!receiver.packet(realTime,sizeof(realTime),sink));
    assert(receiver.packet(end,sizeof(end),sink));
    assert((bytes==std::vector<uint8_t>{0xf0,0x7d,0x42,0x41,1,0,0xf8,1,2,0xf7}));
  }
  // The legacy extra timestamp on an ordinary continuation is rejected.
  {
    lite_ble::SysExReceiver receiver;auto sink=[](uint8_t){return false;};
    const uint8_t start[]={0x80,0x80,0xf0,0x7d};
    const uint8_t invalid[]={0x80,0xf0,0x01,0x02};
    receiver.packet(start,sizeof(start),sink);receiver.packet(invalid,sizeof(invalid),sink);
    assert(receiver.rejected==1&&!receiver.active());
    const uint8_t wrongHeader[]={0xc0,0x80,0xf0};receiver.packet(wrongHeader,sizeof(wrongHeader),sink);
    assert(receiver.rejected==2);receiver.reset();assert(!receiver.active());
  }
  uint8_t packet[20],invalid[]={0xf0,0x7d,0x90};
  assert(!lite_ble::sysexSlice(invalid,sizeof(invalid),23,0,packet,sizeof(packet)).consumed);
}
