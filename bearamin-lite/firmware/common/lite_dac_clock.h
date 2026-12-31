#pragma once
#include <cstdint>
namespace lite_dac_clock {
// begin() can succeed without changing an already initialized bus clock.
// Apply the requested clock explicitly and propagate either SDK failure.
template<class Wire>
bool beginAtClock(Wire& wire,uint8_t sda,uint8_t scl,uint32_t frequency,uint16_t timeoutMs){
  const bool started=wire.begin(sda,scl,frequency);
  wire.setTimeOut(timeoutMs);
  return started&&wire.setClock(frequency);
}
} // namespace lite_dac_clock
