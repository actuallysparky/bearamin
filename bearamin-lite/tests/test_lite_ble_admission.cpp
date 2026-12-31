#include "../firmware/BearaminLiteMidi/lite_ble_admission.h"
#include "../firmware/common/bearcv_sensor_startup.h"
#include <cassert>
#include <array>
int main(){
  using Address=std::array<unsigned char,7>;
  const Address known={0,1,2,3,4,5,6},privateAddress={1,7,8,9,10,11,12},stranger={0,9,9,9,9,9,9};
  lite_ble::BondSnapshot<Address,2> bonds;
  assert(bonds.capture(1,[&](size_t){return known;}));
  assert(!bonds.contains(privateAddress)); // unresolved at connect
  assert(bonds.contains(known)); // identity resolved at authentication
  assert(lite_ble::authenticatedAdmission(true,true,true,bonds.contains(known),false));
  assert(!lite_ble::authenticatedAdmission(true,true,true,bonds.contains(stranger),false));
  for(int bits=0;bits<32;++bits){
    const bool current=bits&1,encrypted=bits&2,bonded=bits&4,previous=bits&8,open=bits&16;
    const bool result=lite_ble::authenticatedAdmission(current,encrypted,bonded,previous,open);
    assert(result==(current&&encrypted&&bonded&&(previous||open)));
  }
  assert(!bonds.capture(3,[&](size_t){return known;}));assert(!bonds.contains(known));
  int starts=0,recoveries=0;
  assert(bearcv::initializeSensorBounded([&](){return ++starts==2;},[&](){++recoveries;}));
  assert(starts==2&&recoveries==1);
  starts=recoveries=0;
  assert(!bearcv::initializeSensorBounded([&](){++starts;return false;},[&](){++recoveries;}));
  assert(starts==3&&recoveries==2);
  starts=recoveries=0;
  assert(bearcv::initializeSensorBounded([&](){++starts;return true;},[&](){++recoveries;}));
  assert(starts==1&&recoveries==0);
}
