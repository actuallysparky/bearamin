#include "../firmware/BearaminLiteMidi/lite_sensor_recovery.h"
#include <cassert>

int main() {
  lite_sensor::Recovery sensor;
  constexpr uint32_t limit = 250;
  uint32_t now = UINT32_MAX - 100;
  sensor.restartWatch(now);
  assert(sensor.frame(now, limit));
  assert(!sensor.stale(now + limit, limit));
  assert(sensor.stale(now + limit + 1, limit));
  sensor.failed(now);
  for (int retry = 0; retry < 100; ++retry) {
    assert(sensor.active());
    assert(!sensor.retryDue(now + 1999));
    now += 2000;
    assert(sensor.retryDue(now));
    sensor.attempting();
    sensor.failed(now);
  }
  assert(sensor.attempts() == 100);
  sensor.initialized(now);
  assert(!sensor.frame(now + 67, limit));
  assert(sensor.active());
  assert(!sensor.frame(now + 400, limit));
  assert(sensor.frame(now + 467, limit));
  assert(!sensor.active());
  sensor.failed(now + 500);
  assert(!sensor.frame(now + 567, limit));
  sensor.initialized(now + 2500);
  assert(!sensor.frame(now + 2567, limit));
  sensor.restartWatch(now + 2600);
  assert(!sensor.frame(now + 2667, limit));
  assert(sensor.frame(now + 2734, limit));
  assert(!sensor.active());
}
