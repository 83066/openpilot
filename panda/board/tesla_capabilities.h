#pragma once

// Upper bits of controls_allowed_sp_pkt. Keep the legacy permission bits and
// health.h wire layout intact. Only the three exact V1 combinations are valid.
#define TESLA_CAPS_MASK 0xFCU
#define TESLA_CAPS_V1 0x10U
#define TESLA_CAPS_V1_LONG 0x18U
#define TESLA_CAPS_V1_WHEEL 0x1CU

static inline uint8_t tesla_capabilities(bool longitudinal, bool wheel) {
  return (uint8_t)(longitudinal ? (wheel ? TESLA_CAPS_V1_WHEEL : TESLA_CAPS_V1_LONG) : TESLA_CAPS_V1);
}
