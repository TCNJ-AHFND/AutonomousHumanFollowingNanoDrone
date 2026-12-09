/*
 * tracking_packet.h - person-tracking message sent from the tracker (PC, later the AI-deck)
 * to the Crazyflie over the CRTP app channel (cflib: cf.appchannel.send_packet(data)).
 *
 * Mirrors humanfollow/telemetry.py (CRTP_FORMAT "<BBBbhhHBBIHhh", 22 bytes). Keep both in sync;
 * tests/test_humanfollow.py checks that the field list below matches the Python format.
 * App channel payloads are at most 30 bytes, so there is room for 8 more bytes in version 1.
 */
#pragma once

#include <stdint.h>

#define TRACKING_PACKET_VERSION 1

/* flags */
#define TRACKING_FLAG_TARGET_VALID          (1u << 0)  /* a target is selected (tracking or coasting) */
#define TRACKING_FLAG_DETECTED              (1u << 1)  /* target detected in this frame (not predicted) */
#define TRACKING_FLAG_RELIABLE              (1u << 2)  /* no unreliable_reasons: safe to act on */
#define TRACKING_FLAG_DISTANCE_UPPER_BOUND  (1u << 3)  /* person cut off by the image: closer than distance_mm */

/* zone */
#define TRACKING_ZONE_LEFT    (-1)
#define TRACKING_ZONE_CENTER  (0)
#define TRACKING_ZONE_RIGHT   (1)

typedef struct __attribute__((packed)) {
  uint8_t  version;          /* TRACKING_PACKET_VERSION */
  uint8_t  flags;            /* TRACKING_FLAG_* */
  uint8_t  target_id;        /* tracker's id of the person, mod 256 */
  int8_t   zone;             /* TRACKING_ZONE_*; 0 when no target */
  int16_t  x_offset;         /* box centre, -10000 (left edge) .. +10000 (right edge) */
  int16_t  bearing_cdeg;     /* angle to the person, 0.01 deg, + = right */
  uint16_t distance_mm;      /* straight-line distance estimate, 0 = unknown */
  uint8_t  confidence;       /* 0..255 = 0..1 */
  uint8_t  reserved;         /* 0 */
  uint32_t timestamp_ms;     /* frame capture time on the tracker's clock (wraps) */
  uint16_t seq;              /* increments by one per packet; gaps = lost packets */
  int16_t  cmd_forward_mmps; /* suggested forward speed, mm/s (+ = toward the person) */
  int16_t  cmd_yaw_cdps;     /* suggested yaw rate, 0.01 deg/s, + = turn right (clockwise) */
} tracking_packet_t;

_Static_assert(sizeof(tracking_packet_t) == 22, "tracking_packet_t must be 22 bytes");


/*
 * gnc_target_packet_t - target error for guidance/control, 28 bytes, sent on the app channel
 * next to (or instead of) tracking_packet_t. Mirrors humanfollow/gnc.py (GNC_FORMAT
 * "<BBBBIHhhhhhhhBBBB"). Tell the two packets apart by their size (22 vs 28 bytes).
 *
 * FRAME: Crazyflie body frame, x forward, y left; angles + = counter-clockwise (LEFT).
 * (tracking_packet_t's bearing and yaw command use + = RIGHT.)
 */
#define GNC_PACKET_VERSION 1

#define GNC_FLAG_VALID              (1u << 0)  /* a target is selected */
#define GNC_FLAG_MEASURED           (1u << 1)  /* detected in this frame (else predicted) */
#define GNC_FLAG_RELIABLE           (1u << 2)  /* safe to act on */
#define GNC_FLAG_RANGE_UPPER_BOUND  (1u << 3)  /* real range is smaller: never close in */

typedef struct __attribute__((packed)) {
  uint8_t  version;          /* GNC_PACKET_VERSION */
  uint8_t  flags;            /* GNC_FLAG_* */
  uint8_t  target_id;
  uint8_t  reserved;
  uint32_t timestamp_ms;     /* frame capture time on the tracker's clock */
  uint16_t seq;
  int16_t  x_cm;             /* target position, body frame, forward */
  int16_t  y_cm;             /* target position, left */
  int16_t  vx_cmps;          /* target velocity relative to the drone, forward */
  int16_t  vy_cmps;          /* left */
  int16_t  range_error_cm;   /* range - desired follow distance; + = too far */
  int16_t  yaw_error_mrad;   /* + = turn left (CCW) to centre the target */
  int16_t  yaw_rate_mradps;  /* rate of the target's direction, + = moving left */
  uint8_t  sigma_x_cm;       /* 1-sigma, 255 = unknown */
  uint8_t  sigma_y_cm;
  uint8_t  sigma_yaw_ddeg;   /* 0.1 deg units */
  uint8_t  age_10ms;         /* time since the last real measurement, 10 ms units, 255 = >= 2.55 s */
} gnc_target_packet_t;

_Static_assert(sizeof(gnc_target_packet_t) == 28, "gnc_target_packet_t must be 28 bytes");
