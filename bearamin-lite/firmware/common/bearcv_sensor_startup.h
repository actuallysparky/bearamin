#pragma once
#include <cstddef>
namespace bearcv {
// Startup only: outputs remain safe until the caller finishes initialization.
// A missing sensor remains a bounded failure, never an endless retry loop.
template<class Initialize,class Recover> bool initializeSensorBounded(Initialize initialize,Recover recover) {
  constexpr size_t attempts=3;
  for(size_t i=0;i<attempts;++i){
    if(initialize())return true;
    if(i+1<attempts)recover();
  }
  return false;
}
}
