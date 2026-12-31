#include "../firmware/common/lite_dac_clock.h"
#include <cassert>
struct Wire {
 bool active=false,beginOk=true,clockOk=true;uint32_t clock=0;uint16_t timeout=0;int clockCalls=0;
 bool begin(uint8_t sda,uint8_t scl,uint32_t frequency){assert(sda==36&&scl==35);if(!beginOk)return false;if(!active){active=true;clock=frequency;}return true;}
 void setTimeOut(uint16_t value){timeout=value;}
 bool setClock(uint32_t value){++clockCalls;if(!clockOk)return false;clock=value;return true;}
};
int main(){using lite_dac_clock::beginAtClock;
 Wire wire;assert(beginAtClock(wire,36,35,100000,20));assert(wire.clock==100000&&wire.timeout==20);
 // Match the pinned SDK's repeated begin behavior, then verify explicit correction.
 assert(wire.begin(36,35,400000)&&wire.clock==100000);
 assert(beginAtClock(wire,36,35,400000,20));assert(wire.clock==400000);
 assert(beginAtClock(wire,36,35,100000,20));assert(wire.clock==100000); // busy/EEPROM path remains slow when requested
 wire.clockOk=false;assert(!beginAtClock(wire,36,35,400000,20));
 Wire failed;failed.beginOk=false;assert(!beginAtClock(failed,36,35,400000,20));assert(failed.clockCalls==0&&failed.timeout==20);
}
