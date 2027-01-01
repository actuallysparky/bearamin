#include "../firmware/BearaminVirtual2040/gesture_processing.h"
#include <array>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>
using virtual_editor::Settings;

bearfield::DepthFrame8x8 depth(unsigned mm, unsigned count=4) {
  bearfield::DepthFrame8x8 frame{};
  for (unsigned i=0;i<count;++i) {
    unsigned cell=17+i;
    frame.distanceMm[cell]=mm;
    frame.validMask|=uint64_t{1}<<cell;
  }
  return frame;
}
bearfield::ProcessedFieldState sample(const Settings& settings, unsigned mm) {
  bearfield::Processor processor(virtual_editor::feelProfile(settings));
  auto frame=virtual_editor::orient(depth(mm),settings);
  bearfield::ProcessedFieldState field{};
  for (unsigned i=0;i<30;++i) field=processor.process(bearcv_spank::playable(frame,settings.near,settings.far),1000000+i*66667);
  return field;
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

int main(int argc,char** argv) {
  testStrikeClock();
  Settings settings;settings.smoothing=0;
  auto profile=virtual_editor::feelProfile(settings);
  assert(profile.minimumDepthMm==60 && profile.playableMaximumMm==600);
  auto middle=sample(settings,300);
  assert(middle.present);
  auto normal=virtual_editor::gesture(middle,settings);
  settings.mirror=true;
  auto mirrored=virtual_editor::gesture(sample(settings,300),settings);
  assert(std::abs(int(normal.x)+int(mirrored.x)-4095)<=1);
  settings.mirror=false;
  for (int rotation:{0,90,180,270}) {
    settings.rotation=rotation;
    auto raw=depth(300);auto oriented=virtual_editor::orient(raw,settings);
    assert(__builtin_popcountll(oriented.validMask)==4);
    if(rotation)assert(raw.validMask!=oriented.validMask);
  }
  settings.rotation=0;
  settings.near=150;assert(sample(settings,300).zNorm12>middle.zNorm12);
  settings.near=60;settings.far=900;assert(sample(settings,300).zNorm12>middle.zNorm12);
  settings.far=600;settings.cells=5;assert(!sample(settings,300).present);
  settings.cells=4;
  for(int hold:{0,500}) {
    settings.hold=hold;
    bearfield::Processor processor(virtual_editor::feelProfile(settings));
    processor.process(depth(300),1000000);
    assert(processor.process(depth(0,0),1100000).present==(hold==500));
  }
  settings.hold=250;
  for (int smoothing:{0,500}) {
    settings.smoothing=smoothing;
    bearfield::Processor processor(virtual_editor::feelProfile(settings));
    auto first=processor.process(depth(500),1000000);
    auto next=processor.process(depth(100),1066667);
    assert(next.present);
    if(smoothing==0)assert(next.zNorm12==sample(settings,100).zNorm12);
    else assert(next.zNorm12<sample(Settings{},100).zNorm12);
    (void)first;
  }
  settings.smoothing=0;
  for (unsigned mm : {59,60,600,601}) assert(sample(settings,mm).present==(mm>=60 && mm<=600));
  for (int hold : {0, 50, 250}) {
    settings.hold = hold;
    bearfield::Processor processor(virtual_editor::feelProfile(settings));
    bearcv_spank::Detector detector;
    bool noteHeld = false;
    int noteOns = 0;
    uint64_t time = 1000000;
    for (int mm : {330, 290, 250, 200, 140, 0, 140, 140}) {
      const auto frame = bearcv_spank::playable(depth(mm), settings.near, settings.far);
      auto field = virtual_editor::processGesture(processor, detector, frame, settings, time);
      virtual_editor::performanceMidi(field, settings, noteHeld, [&](int status, int, int) {
        if ((status & 0xf0) == 0x90) ++noteOns;
      });
      assert(field.spankHeld == noteHeld);
      time += 67000;
    }
    assert(noteOns == 1 && noteHeld == (hold == 250));
  }
  settings.hold = 250;
  auto strike = [](const Settings& cfg, bool background, bool stationary) {
    bearfield::Processor processor(virtual_editor::feelProfile(cfg));
    bearcv_spank::Detector detector;
    auto step = [&](unsigned i, unsigned mm) {
      auto frame = depth(mm,16);
      if (background) {
        unsigned count = stationary ? (i<3 ? 17 : i==3 ? 16 : 15) : 48;
        for (unsigned j=0; j<64 && count; ++j) {
          if (frame.validMask & (uint64_t{1}<<j)) continue;
          frame.validMask |= uint64_t{1}<<j;
          frame.distanceMm[j] = 1100;
          --count;
        }
      }
      return virtual_editor::processGesture(processor,detector,bearcv_spank::playable(frame,cfg.near,cfg.far),cfg,1000000+i*67000);
    };
    for (unsigned i=0; i<4; ++i)
      assert(!step(i,stationary ? 110 : i<3 ? 260 : 190).spankHeld);
    bool held = step(4,110).spankHeld;
    assert(step(5,240).spankHeld == held);
    assert(!step(6,240).spankHeld);
    if (stationary) return held;
    for (unsigned i=7;i<15;++i) step(i,260);
    step(15,190);
    assert(step(16,110).spankHeld == (held && cfg.cooldown<=300));
    return held;
  };
  for (bool background : {false,true}) {
    assert(strike(settings,background,false));
    assert(!strike(settings,background,true));
  }
  settings.spankSpeed=2000;
  assert(!strike(settings,false,false));
  settings.spankSpeed=50;
  settings.spankDepth=100;
  assert(!strike(settings,false,false));
  settings.spankDepth=200;
  settings.cooldown=2000;
  assert(strike(settings,false,false));
  settings.cooldown=50;
  assert(strike(settings,false,false));
  bearfield::ProcessedFieldState field{};
  field.present=true;field.spankHeld=true;field.xMilli=250;field.yMilli=500;field.xNorm12=1024;field.yNorm12=2048;field.zNorm12=3072;
  for(int axis=0;axis<3;++axis)for(int curve=0;curve<3;++curve)for(bool invert:{false,true}) {
    Settings cfg;int* curves[]={&cfg.curveX,&cfg.curveY,&cfg.curveZ};
    bool* inversions[]={&cfg.invertX,&cfg.invertY,&cfg.invertZ};
    *curves[axis]=curve;*inversions[axis]=invert;
    auto gesture=virtual_editor::gesture(field,cfg);
    unsigned norms[]={field.xNorm12,field.yNorm12,field.zNorm12};
    float expected=norms[axis]/4095.f;if(invert)expected=1-expected;
    if(curve==1)expected=std::sqrt(expected);if(curve==2)expected*=expected;
    unsigned axes[]={gesture.x,gesture.y,gesture.z};
    assert(std::abs(int(axes[axis])-int(std::lround(expected*4095)))<=1);
    std::vector<std::array<unsigned,3>> events;bool held=false;
    virtual_editor::performanceMidi(field,cfg,held,[&](unsigned a,unsigned b,unsigned c){events.push_back({a,b,c});});
    assert(events[axis][2]==unsigned(std::lround(expected*127)));
  }
  for(bool presence:{false,true})for(bool spank:{false,true}) {
    Settings cfg;cfg.presenceEnabled=presence;cfg.spankEnabled=spank;
    cfg.channel=16;cfg.ccX=80;cfg.ccY=81;cfg.ccZ=82;cfg.ccPresence=83;cfg.note=64;cfg.velocity=90;
    auto gesture=virtual_editor::gesture(field,cfg);
    assert(gesture.present && gesture.presence==presence && gesture.spank==spank);
    assert(gesture.centroidX==250 && gesture.centroidY==500);
    std::vector<std::array<unsigned,3>> events;bool held=false;
    virtual_editor::performanceMidi(field,cfg,held,[&](unsigned a,unsigned b,unsigned c){events.push_back({a,b,c});});
    assert(events[0][0]==0xbf && events[0][1]==80);
    assert(events[1][1]==81 && events[2][1]==82);
    assert(events.size()==3+unsigned(presence)+unsigned(spank));
    if(presence)assert(events[3][1]==83 && events[3][2]==127);
    if(spank)assert((events.back()==std::array<unsigned,3>{0x9f,64,90}));
    field.spankHeld=false;
    virtual_editor::performanceMidi(field,cfg,held,[&](unsigned a,unsigned b,unsigned c){events.push_back({a,b,c});});
    if(spank)assert((events.back()==std::array<unsigned,3>{0x8f,64,0}));
    field.spankHeld=true;
  }
  // Emit real firmware wire frames for consumption by the actual Rack modules.
  if(argc==2) {
    std::ofstream output(argv[1]);
    int16_t mm[64];uint8_t status[64];
    for(unsigned i=0;i<64;++i){mm[i]=300;status[i]=5;}
    unsigned cases=0;
    for(bool present:{false,true})for(int rotation:{0,90,180,270})for(bool mirror:{false,true})
      for(int curve:{0,1,2})for(bool invert:{false,true})
        for(bool presence:{false,true})for(bool spank:{false,true}) {
          field.present=present;
          Settings cfg;cfg.rotation=rotation;cfg.mirror=mirror;
          cfg.near=100;cfg.far=rotation==0?300:900;
          cfg.curveX=cfg.curveY=cfg.curveZ=curve;cfg.invertX=cfg.invertY=cfg.invertZ=invert;
          cfg.presenceEnabled=presence;cfg.spankEnabled=spank;
          auto gesture=virtual_editor::gesture(field,cfg);
          assert(gesture.nearMm==cfg.near && gesture.farMm==cfg.far);
          char wire[1024];auto n=bearamin_virtual::frameLine(wire,sizeof(wire),1,++cases,1000000,mm,status,&gesture);
          assert(n>0 && n<1024);output.write(wire,n);
        }
    assert(cases==384);
  }
  puts("Gesture settings, MIDI routing, gates, high-resolution curves and 384 Rack fixtures passed");
}
