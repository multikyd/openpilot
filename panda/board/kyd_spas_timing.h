#pragma once

#include <stdint.h>

// Optional read-only timing snapshot carried separately from the standard health packet.
#define HEALTH_FLAG_KYD_TIMING_SUPPORTED ((uint16_t)1U << 10)
#define HEALTH_FLAG_KYD_TIMING_ACTIVE    ((uint16_t)1U << 11)
#define KYD_TIMING_READ 0xc7U
#define KYD_TIMING_VERSION 1U
typedef struct {
  uint32_t version;
  uint32_t stock_rx;
  uint32_t matched;
  uint32_t replaced;
  uint32_t expired;
  uint32_t cancelled;
  uint32_t last_wait_us;
  uint32_t waiting;
} KydTimingPacket;
