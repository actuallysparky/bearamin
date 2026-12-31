#define LITE_RELEASE_CV250 1
#include "../firmware/BearaminLiteMidi/lite_release_profile.h"
#include "../firmware/BearaminLiteMidi/lite_contract.h"
#include <cassert>
#if !defined(LITE_CV250_EXPERIMENT) || !defined(LITE_ASYNC_SENSOR_EXPERIMENT) || !defined(LITE_DAC_CLOCK_EXPERIMENT) || !defined(LITE_CV_PRIORITY_EXPERIMENT) || !defined(LITE_BLE_SYSEX_FIX_EXPERIMENT)
#error "Missing measured release feature"
#endif
#if defined(LITE_TIMING_EXPERIMENT) || defined(LITE_TIMING_AUTO_CAPTURE) || defined(LITE_TIMING_HANDSHAKE) || defined(LITE_STARTUP_DIAGNOSTICS) || defined(LITE_EXPERIMENT_AUTO_RECOVERY) || defined(LITE_BLE_LINK_DIAGNOSTICS)
#error "Unit tools leaked into release profile"
#endif
int main(){
  uint8_t wire[128],packet[244];const char json[]="{\"probe\":1}";
  const auto length=lite::encode(json,sizeof(json)-1,wire,sizeof(wire));
  auto part=lite::bleSlice(wire,length,23,0,packet,sizeof(packet));
  assert(part.consumed&&packet[2]==0xf0);
  lite_ble::SysExReceiver receive;lite::Decoder decoder;bool complete=false;size_t offset=0;
  while(offset<length){part=lite::bleSlice(wire+offset,length-offset,23,0,packet,sizeof(packet));assert(part.consumed);
    complete|=receive.packet(packet,part.length,[&](uint8_t b){return decoder.feed(b,1);});offset+=part.consumed;}
  assert(complete);
}
