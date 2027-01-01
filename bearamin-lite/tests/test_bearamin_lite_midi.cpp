#include "../firmware/BearaminLiteMidi/lite_contract.h"
#include "../firmware/BearaminLiteMidi/lite_preview.h"
#include "../firmware/common/bearcv_spank.h"
#include <cassert>
#include <vector>
#include <string>
#include <iostream>
#include "../firmware/BearaminLiteMidi/lite_settings_json.h"
struct Endpoint:lite::PerformanceState {size_t length=0,offset=0;bool replyIsPreview=true;};
void testHeldStrikeDropout() {
  for (int hold : {0, 50, 250}) {
    auto profile = bearfield::BearCvV1();
    profile.presenceHoldMs = hold;
    bearfield::Processor processor(profile);
    bearcv_spank::Detector detector;
    lite::PerformanceState endpoint;
    endpoint.ready = true;
    lite::Settings settings;
    settings.hold = hold;
    uint16_t axes[3] = {};
    unsigned onsets = 0;
    uint32_t time = 1000;
    for (int depth : {330, 290, 250, 200, 140, 0, 140, 140}) {
      bearfield::DepthFrame8x8 frame{};
      frame.validMask = depth ? 15 : 0;
      for (int i = 0; i < 4; ++i) frame.distanceMm[i] = depth;
      auto field = processor.process(frame, time * 1000);
      detector.apply(frame, field, time, 150, 250, 300, 4);
      endpoint.sample(settings, true, field.present, field.spankHeld, axes);
      assert(endpoint.noteHeld == field.spankHeld);
      while (const auto* event = endpoint.events.front()) {
        if ((event->status & 0xf0) == 0x90) ++onsets;
        endpoint.events.pop();
      }
      time += 67;
    }
    assert(onsets == 1 && endpoint.noteHeld == (hold == 250));
  }
}

void testUpdateSilence() {
  lite::Settings settings;
  Endpoint e;
  e.ready = true;
  uint16_t axes[3] = {};
  e.sample(settings, true, true, true, axes);
  e.events.clear(); // Both onsets reached the receiver.
  e.sample(settings, true, false, false, axes);
  e.sample(settings, true, true, true, axes);
  e.prepareUpdate();
  assert(!e.noteHeld && !e.presence);
  unsigned releases = 0;
  lite::transmit(e, settings, false, 4, [](){return true;}, [&](lite::Event event){
    assert(event.b == 0);
    ++releases;
    return true;
  });
  assert(releases == 4 && !e.events.size());
}
void testPreview(){
  assert(!lite::performanceEnabled(false, true));
  assert(!lite::performanceEnabled(true, false));
  assert(lite::performanceEnabled(false, false));
  testHeldStrikeDropout();
  testUpdateSilence();
  lite::PreviewLease lease;assert(!lease.active(0));
  for(double hz:{5.,15.}){
    lease.subscribe(hz,1000);unsigned frames=0;
    for(uint32_t seq=1;seq<=120;++seq){uint32_t now=1000+seq*66;assert(lease.due(now,seq,true));lease.mark(seq);++frames;assert(!lease.due(now+1,seq,true));}
    assert(frames==120);lease.subscribe(5,9000);assert(!lease.due(9001,120,true));assert(lease.due(9001,121,true));assert(!lease.due(9001,121,false));assert(!lease.active(309000));
  }
  assert(!lease.supported(7.5)&&!lease.supported(30));
  lease.subscribe(15,UINT32_MAX-100);assert(lease.active(100));lease.subscribe(0,100);assert(!lease.active(101));
  // Both USB and BLE use the real pump with their packet budgets and slicing.
  // FIFO refusal must preserve events; a started SysEx cannot be interrupted.
  for(int mtu:{0,23,247}){
    Endpoint e;e.ready=true;e.length=350;std::vector<int> order;int capacity=0;
    auto part=[&](){if(!capacity)return false;--capacity;order.push_back(0xf0);size_t n=std::min<size_t>(3,e.length-e.offset);if(mtu){uint8_t wire[350]={},packet[244];auto slice=lite::bleSlice(wire,e.length-e.offset,mtu,0,packet,sizeof(packet));n=slice.consumed;}e.offset+=n;if(e.offset==e.length)e.length=e.offset=0;return true;};
    auto event=[&](lite::Event v){if(!capacity)return false;--capacity;order.push_back(v.status);return true;};
    lite::Settings config;auto pump=[&](bool due){lite::transmit(e,config,due,mtu?4:16,part,event);};
    e.push({0x80,60,0});pump(true);assert(e.events.size()==1&&e.offset==0);
    capacity=1;pump(true);assert(order.back()==0x80&&e.events.size()==0&&e.offset==0);
    capacity=4;pump(true);assert(e.offset>0);size_t started=order.size();e.push({0x90,60,100});
    while(e.length){capacity=100;pump(false);}
    for(size_t i=started;i+1<order.size();++i)assert(order[i]==0xf0);
    assert(order.back()==0x90); // finishes SysEx before note, including BLE MTU 247
    e.length=350;e.offset=0;e.axes[0]=99;capacity=100;auto count=order.size();pump(false);assert(order.size()==count&&e.offset==0);capacity=2;pump(true);assert(order[count]==0xb0&&e.offset>0);
  }
}
void testMidiRange(){
  lite::Settings s;assert(!s.midiFollowsRange);
  lite::PerformanceState usb,ble;usb.ready=ble.ready=true;
  const uint16_t norm[]={0,2048,4095};
  for(float range:{0.0f,0.5f,1.0f}){
    usb.sample(s,true,true,false,norm,range);
    assert(usb.axes[0]==0&&usb.axes[1]==64&&usb.axes[2]==127);
  }
  s.midiFollowsRange=true;
  for(auto* e:{&usb,&ble}){
    e->sample(s,true,true,true,norm,0.0f);
    for(auto v:e->axes)assert(v==64);
    assert(e->noteHeld&&e->presence);
    e->sample(s,true,true,true,norm,0.5f);
    assert(e->axes[0]==32&&e->axes[1]==64&&e->axes[2]==96);
    e->sample(s,true,true,true,norm,1.0f);
    assert(e->axes[0]==0&&e->axes[1]==64&&e->axes[2]==127);
    e->sample(s,false,false,false,norm,0.0f);
    for(auto v:e->axes)assert(v==64);
    assert(!e->noteHeld&&!e->presence);
  }
  for(int curve=0;curve<3;++curve)for(bool invert:{false,true}){
    s.curveX=curve;s.invertX=invert;
    for(uint16_t n=0;n<4096;++n){
      uint16_t values[]={n,n,n};usb.sample(s,true,true,false,values,1.0f);
      assert(usb.axes[0]==lite::mapAxis(n,curve,invert));
      usb.sample(s,true,true,false,values,0.0f);assert(usb.axes[0]==64);
    }
  }
  lite::Record legacy={};legacy.magic=0x42414c54;legacy.schema=1;legacy.generation=7;
  legacy.settings.channel=9;legacy.settings.brightness=73;
  reinterpret_cast<unsigned char*>(&legacy.settings)[offsetof(lite::Settings,midiFollowsRange)]=0xa5;
  legacy.crc=lite::crc32(reinterpret_cast<const uint8_t*>(&legacy),offsetof(lite::Record,crc));
  assert(lite::readStoredRecord(legacy)&&!legacy.settings.midiFollowsRange);
  assert(legacy.settings.channel==9&&legacy.settings.brightness==73&&legacy.generation==7);
  legacy.schema=2;legacy.settings.midiFollowsRange=true;
  legacy.crc=lite::crc32(reinterpret_cast<const uint8_t*>(&legacy),offsetof(lite::Record,crc));
  assert(lite::readStoredRecord(legacy)&&legacy.settings.midiFollowsRange);
  legacy.crc^=1;assert(!lite::readStoredRecord(legacy));
  JsonDocument doc;lite::writeSettings(doc.to<JsonObject>(),s);
  lite::Settings decoded;assert(lite::readSettings(doc.as<JsonObjectConst>(),decoded)&&decoded.midiFollowsRange);
  doc.remove("midiFollowsRange");assert(lite::readSettings(doc.as<JsonObjectConst>(),decoded)&&!decoded.midiFollowsRange);
  doc["midiFollowsRange"]=1;assert(!lite::readSettings(doc.as<JsonObjectConst>(),decoded));
}
static void testStrikeClock() {
  for (uint32_t start : {1000u, 0x80000000u, 3000000000u, 0xffffff00u, 0xfffffe00u}) {
    bearcv_spank::Detector detector;
    auto strike = [&](uint32_t time) {
      for (int depth : {450, 420, 390, 340, 280, 220, 150, 120}) {
        detector.update(true, depth, time);
        time += 67;
      }
      return detector.gate();
    };
    assert(strike(start));
    const uint32_t release = start + 8 * 67;
    detector.update(true, 250, release - 1);
    assert(!detector.update(true, 250, release));
    assert(!detector.update(true, 250, release + 299));
    assert(strike(release + 300));
    detector.reset();
    assert(strike(start));
  }
}

int main(){
  testStrikeClock();
  testPreview();testMidiRange();
  JsonDocument settings;lite::Settings s;lite::writeSettings(settings.to<JsonObject>(),s);lite::Settings decoded;assert(lite::readSettings(settings.as<JsonObjectConst>(),decoded));assert(settings.size()==28);assert(decoded.channel==1&&decoded.rotation==180&&decoded.brightness==50);settings["channel"]=7;settings["curveX"]="steep";settings["rotation"]="90";assert(lite::readSettings(settings.as<JsonObjectConst>(),decoded)&&decoded.channel==7&&decoded.curveX==2&&decoded.rotation==90);settings["channel"]="1";assert(!lite::readSettings(settings.as<JsonObjectConst>(),decoded));settings["channel"]=1;settings["mirror"]=1;assert(!lite::readSettings(settings.as<JsonObjectConst>(),decoded));settings["mirror"]=false;settings["rotation"]="90oops";assert(!lite::readSettings(settings.as<JsonObjectConst>(),decoded));settings["rotation"]=90;settings["extra"]=true;assert(!lite::readSettings(settings.as<JsonObjectConst>(),decoded));
assert(lite::valid(s));assert(lite::brightnessRaw(50)==16&&lite::brightnessRaw(100)==32&&lite::brightnessRaw(0)==0);
  for(int ch=1;ch<=16;++ch){s.channel=ch;assert(lite::valid(s));}s.channel=17;assert(!lite::valid(s));s=lite::Settings();s.ccY=s.ccX;assert(!lite::valid(s));s=lite::Settings();s.near=s.far;assert(!lite::valid(s));
  assert(lite::pairingOpen(119999,0)&&!lite::pairingOpen(120000,0));assert(lite::pairingOpen(30,UINT32_MAX-20));
  for(int curve=0;curve<3;++curve){uint8_t prev=0;for(int n=0;n<=4095;++n){uint8_t v=lite::mapAxis(n,curve,false);assert(v>=prev);prev=v;}assert(prev==127);assert(lite::mapAxis(0,curve,true)==127);assert(lite::mapAxis(4095,curve,true)==0);}
  uint8_t wire[lite::kMaxWire];lite::Decoder decoder;
  for(size_t n=1;n<=4096;++n){std::string text(n,'a');text.back()=char(0xc3);size_t len=lite::encode(text.data(),n,wire,sizeof(wire));assert(len);bool complete=false;for(size_t i=0;i<len;++i){if(i==6)assert(!decoder.feed(0xf8,100));if(decoder.feed(wire[i],100)){assert(i==len-1);complete=true;}}assert(complete);assert(memcmp(decoder.json,text.data(),n)==0);assert(decoder.json[n]==0);}
  for(uint16_t mtu:{uint16_t(23),uint16_t(247)}){std::string text(4096,'b');size_t length=lite::encode(text.data(),text.size(),wire,sizeof(wire)),offset=0;decoder.reset();bool complete=false;while(offset<length){uint8_t packet[244];auto chunk=lite::bleSlice(wire+offset,length-offset,mtu,8191,packet,sizeof(packet));assert(chunk.consumed&&chunk.length<=size_t(mtu-3));for(size_t i=2;i<chunk.length;++i){uint8_t v=packet[i];if((v&128)&&v!=0xf0&&v!=0xf7)continue;complete|=decoder.feed(v,500);}offset+=chunk.consumed;}assert(complete&&std::string(decoder.json)==text);}
  assert(lite::encode("a",4097,wire,sizeof(wire))==0);decoder.feed(0xf0,0);decoder.expire(1001);assert(decoder.rejected);assert(!decoder.feed(0xf7,1002));
  const char*text="{\"op\":\"identity\",\"request\":1,\"data\":{\"protocol\":1}}";size_t len=lite::encode(text,strlen(text),wire,sizeof(wire));bool complete=false;for(size_t i=0;i<len;++i)complete|=decoder.feed(wire[i],2000);assert(complete&&std::string(decoder.json)==text);
  // USB packets may be spread over loops. A previous loop's captured time
  // precedes the decoder start; it must not appear as a huge elapsed interval.
  {
    lite::Decoder split;std::string message(420,'x');
    size_t n=lite::encode(message.data(),message.size(),wire,sizeof(wire));bool done=false;
    for(size_t i=0;i<n;++i){
      uint32_t t=10000+uint32_t(i/144)*3;
      done|=split.feed(wire[i],t);
      if(i==143)split.expire(t-1);
    }
    assert(done&&std::string(split.json)==message&&split.rejected==0);
  }
  {
    lite::Decoder wrap;assert(!wrap.feed(0xf0,UINT32_MAX-4));
    wrap.expire(UINT32_MAX-5);assert(wrap.rejected==0);
    wrap.expire(996);assert(wrap.rejected==1);
  }
  decoder.feed(0xf0,3000);decoder.feed(0x7d,3000);decoder.feed(0x99,3000);assert(!decoder.feed(0xf7,3000));
  lite::PerformanceState state;state.ready=true;s=lite::Settings();uint16_t norm[]={0,2048,4095};state.sample(s,true,true,true,norm);assert(state.events.size()==2);assert(state.events.front()->status==0xb0&&state.events.front()->a==23&&state.events.front()->b==127);state.events.pop();assert(state.events.front()->status==0x90&&state.events.front()->a==60&&state.events.front()->b==100);state.events.pop();assert(state.axes[0]==0&&state.axes[1]==64&&state.axes[2]==127);
  state.sample(s,true,true,true,norm);assert(!state.events.size());state.sample(s,false,true,true,norm);assert(state.events.size()==2&&state.axes[2]==0);state.events.pop();assert(state.events.front()->status==0x80);state.events.clear();state.sample(s,true,true,true,norm);state.events.clear();s.channel=9;s.note=62;state.sample(s,true,true,true,norm);assert(state.events.size()==4);assert(state.events.front()->status==0x80&&state.events.front()->a==60);state.events.pop();assert(state.events.front()->status==0xb0&&state.events.front()->b==0);state.events.pop();assert(state.events.front()->status==0xb8);state.events.pop();assert(state.events.front()->status==0x98&&state.events.front()->a==62);
  state.events.clear();for(int i=0;i<32;++i)assert(state.push({0x90,60,1}));assert(!state.push({0x80,60,0})&&state.panic&&state.events.overflow==1&&state.events.size()==0&&state.panicMask==1);
  assert(lite::crc32(reinterpret_cast<const uint8_t*>("123456789"),9)==0xcbf43926);
  std::cout<<"Lite MIDI: settings, mappings, 4096 parser sizes, timeout, rollover, fault release, channel/note transitions and overflow PASS\n";
}
