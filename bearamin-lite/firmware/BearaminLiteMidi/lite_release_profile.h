#pragma once
#ifdef LITE_RELEASE_CV250
// Keep the measured scheduling features, without bench recorder/recovery tools.
#if defined(LITE_TIMING_EXPERIMENT) || defined(LITE_TIMING_AUTO_CAPTURE) || defined(LITE_TIMING_HANDSHAKE) || defined(LITE_STARTUP_DIAGNOSTICS) || defined(LITE_BLE_LINK_DIAGNOSTICS) || defined(LITE_EXPERIMENT_AUTO_RECOVERY)
#error "Release profile cannot include unit qualification instrumentation"
#endif
#define LITE_CV250_EXPERIMENT 1
#define LITE_DAC_CLOCK_EXPERIMENT 1
#define LITE_ASYNC_SENSOR_EXPERIMENT 1
#define LITE_CV_PRIORITY_EXPERIMENT 1
#define LITE_BLE_SYSEX_FIX_EXPERIMENT 1
#endif
