#pragma once
#include "lite_commission_contract.h"

namespace lite_runtime {
namespace commissioning {
using namespace lite_commission;
Preferences store;
Sequence sequence;
Frames frames;
bool storeOpen=false;
bool drew=false;
Phase drawnPhase=Phase::Ready;
Sweep::Stage drawnStage=Sweep::Stage::Done;
uint32_t lastSample=0,lastFrameSequence=0,lastSafe=0;
uint8_t gravitySamples=0,gravityCtrl2=0;
uint16_t gravityReads=0;
float gravitySquared=0;

uint32_t lastGravity=0;

bool scratch(){
 const uint8_t pattern[]={0x5A,0xC3,0x96,0x69,0x00,0xFF,0xA5,0x3C};
 uint8_t actual[sizeof(pattern)]={};
 const bool wrote=store.putBytes("scratch",pattern,sizeof(pattern))==sizeof(pattern);
 const bool read=wrote&&store.getBytesLength("scratch")==sizeof(pattern)&&
                 store.getBytes("scratch",actual,sizeof(actual))==sizeof(actual)&&
                 memcmp(actual,pattern,sizeof(pattern))==0;
 const bool removed=store.remove("scratch")&&!store.isKey("scratch");
 return read&&removed;
}
bool gravity(){
 if(!imuReady)return false;
 uint8_t raw[6]={},ctrl2=0;
 Wire.end();Wire.begin(11,12,400000);Wire.setTimeOut(20);
 const bool ok=qmiRead(0x03,&ctrl2,1)&&qmiRead(0x35,raw,sizeof(raw));
 Wire.end();Wire.begin(kSensorSdaPin,kSensorSclPin,400000);Wire.setTimeOut(20);
 if(!ok)return false;
 const int16_t x=static_cast<int16_t>((raw[1]<<8)|raw[0]);
 const int16_t y=static_cast<int16_t>((raw[3]<<8)|raw[2]);
 const int16_t z=static_cast<int16_t>((raw[5]<<8)|raw[4]);
 ++gravityReads;gravityCtrl2=ctrl2;gravitySquared=accelerationSquared(ctrl2,x,y,z);
 return plausibleGravity(ctrl2,x,y,z);
}
void draw(){
 const auto phase=sequence.phase;
 if(drew&&drawnPhase==phase&&drawnStage==sequence.sweep.stage)return;
 drew=true;drawnPhase=phase;drawnStage=sequence.sweep.stage;
 const uint8_t old=displayBrightness;
 setDisplayBrightness(32);
 display.clear();
 auto point=[](uint8_t x,uint8_t y,uint32_t color){display.setPixelColor(bearfield::displayPixelIndex(x,y,kDisplayMount),displayColor(color));};
 if(phase==Phase::Red||phase==Phase::Green||phase==Phase::Blue){
  const uint32_t color=phase==Phase::Red?0xFF0000:phase==Phase::Green?0x00FF00:0x0000FF;
  for(uint8_t y=0;y<8;++y)for(uint8_t x=0;x<8;++x)point(x,y,color);
 }else if(phase==Phase::Range||phase==Phase::Slew){
  // Direction tells which way to turn; screen half identifies the knob.
  for(uint8_t y=0;y<8;++y){
   const uint8_t row=knobArrowRow(phase,sequence.sweep.stage,y);
   for(uint8_t x=0;x<8;++x)if(row&(1u<<x))point(x,y,0xFFFFFF);
  }
 }else if(phase==Phase::Check){
  const uint8_t xy[][2]={{1,4},{2,5},{3,6},{4,5},{5,4},{6,3},{7,2}};
  for(auto &p:xy)point(p[0],p[1],0x00FF00);
 }else if(phase==Phase::Failed){
  for(uint8_t i=0;i<8;++i){point(i,i,0xFF0000);point(7-i,i,0xFF0000);}
 }else {point(3,3,0xFF8000);point(4,4,0xFF8000);}
 display.show();
 setDisplayBrightness(old);
 Serial.printf("COMMISSION phase=%s failure=%s\n",name(phase),name(sequence.failure));
}
void begin(uint32_t now){
 storeOpen=store.begin("bear-commission",false);
 sequence.begin(now,storeOpen?store.getUInt("pass",0):0);
 if(!sequence.active()){store.end();storeOpen=false;return;}
 if(!storeOpen||!scratch())sequence.fail(Failure::Storage);
 else if(!dacReady)sequence.fail(Failure::Dac);
 else if(!sensorReady||matrixSensor.getResolution()!=64||matrixSensor.getRangingFrequency()!=15)sequence.fail(Failure::Sensor);
 else if(!imuReady)sequence.fail(Failure::Imu);
 frames.begin(millis());lastFrameSequence=sourceSequence;lastSafe=millis();lastGravity=0;lastSample=0;gravitySamples=0;
 forceSafeOutputs();draw();
}
// Sensor polling remains the normal acquisition mechanism; CV and MIDI performance
// remain inhibited throughout commissioning, even when a check fails.
void tick(uint32_t now){
 if(!sequence.active())return;
 if(uint32_t(now-lastSafe)>=100){lastSafe=now;forceSafeOutputs();}
 if(sequence.phase!=Phase::Failed&&sequence.phase!=Phase::Check){
  if(!dacReady)sequence.fail(Failure::Dac);
  else if(!sensorReady||outputFault||(sequence.phase!=Phase::Automatic&&(!lastSensorFrameMs||uint32_t(now-lastSensorFrameMs)>kSensorStaleMs)))sequence.fail(Failure::Sensor);
 }
 if(sequence.phase==Phase::Automatic){
  if(sourceSequence!=lastFrameSequence){lastFrameSequence=sourceSequence;frames.frame(lastSensorFrameMs);}
  if(gravitySamples<8&&uint32_t(now-lastGravity)>=50){lastGravity=now;if(gravity())++gravitySamples;}
  if(frames.elapsed(now)){
   if(!frames.healthy(now))sequence.fail(Failure::Sensor);
   else if(gravitySamples<8)sequence.fail(Failure::Imu);
   else sequence.automatic(now);
  }
 }else if(sequence.phase==Phase::Save){
  const bool ok=storeOpen&&store.putUInt("pass",kPassMarker)==sizeof(uint32_t)&&store.getUInt("pass",0)==kPassMarker;
  sequence.saved(now,ok);
  if(storeOpen){store.end();storeOpen=false;}
 }else if(sequence.phase==Phase::Range||sequence.phase==Phase::Slew){
  if(uint32_t(now-lastSample)>=10){
   lastSample=now;
   // Small averaging window rejects isolated ADC noise without masking endpoints.
   uint32_t total=0;for(int i=0;i<4;++i)total+=analogRead(sequence.phase==Phase::Range?kRangeAdcPin:kSlewAdcPin);
   sequence.tick(now,uint16_t(total/4));
  }
 }else sequence.tick(now,0);
 if(sequence.active())draw();
 else {display.clear();display.show();Serial.println("COMMISSION complete; normal operation");}
}
}
}
