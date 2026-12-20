// Micro Quadruped firmware by Hawkridge (MIT licence, see ../LICENSE).
// Settings a builder may want to change. Values are from docs/firmware-spec.md of the Hawkridge project.
#ifndef QUAD_CONFIG_H
#define QUAD_CONFIG_H

#include <stdint.h>

#define QUAD_FW_NAME "Hawkridge Micro Quadruped"
#define QUAD_FW_VERSION "1.0.0"

// ---- Servo channels -------------------------------------------------------------------------------------------
// Channel order: 0-2 front right, 3-5 front left, 6-8 back right, 9-11 back left; inside each leg hip1, hip2, knee.
// hip1 = servo in the body (leg out to the side), hip2 = upper servo on the leg (leg forward/back), knee = lower servo.
// Signal pins on the Sensor Shield V5 (Arduino Uno numbering).
static const uint8_t QC_SERVO_PIN[12] = {
  4, 3, 2,      // front right: hip1 D4, hip2 D3, knee D2
  7, 6, 5,      // front left:  hip1 D7, hip2 D6, knee D5
  10, 8, 9,     // back right:  hip1 D10, hip2 D8, knee D9
  13, 12, 11    // back left:   hip1 D13, hip2 D12, knee D11
};

// Servo angle (degrees, 0-180) at which each joint is at its zero: hip1 square to the body, hip2 and knee give a
// straight leg hanging straight down. These are the original designer's values; calibrate yours with Z / SAVE.
static const uint8_t QC_DEFAULT_ZERO[12] = {
  83, 89, 164,
  85, 93, 3,
  102, 90, 15,
  90, 99, 175
};

// Which way each servo turns for a positive joint angle (+1 or -1). Flip one entry (or use DIR i) when a servo is
// mounted the other way round.
static const int8_t QC_DEFAULT_DIR[12] = {
  +1, -1, +1,
  -1, +1, -1,
  -1, +1, -1,
  +1, -1, +1
};

// ---- Robot geometry (mm) --------------------------------------------------------------------------------------
static const float QC_BODY_W = 48.302f;   // between the left and right hip1 axes
static const float QC_BODY_L = 91.0f;     // between the front and back hip1 axes
static const float QC_HIP_OFS = 15.151f;  // hip1 axis to the leg plane
static const float QC_UPPER = 40.0f;      // hip2 to knee
static const float QC_LOWER = 40.0f;      // knee to foot
static const float QC_FOOT_OUT = 14.899f; // stand pose: foot this far out from the hip1 axis

// ---- Motion settings ------------------------------------------------------------------------------------------
static const uint32_t QC_BAUD = 115200UL;
static const uint16_t QC_SHIFT_MS = 400;    // body shift at speed 3
static const uint16_t QC_SWING_MS = 200;    // one lift or one place at speed 3
static const uint16_t QC_PAUSE_MS = 100;    // between phases (not scaled by speed)
static const uint16_t QC_RAMP_MS = 800;     // pose change (stand, height, zero) at speed 3
static const uint16_t QC_REST_MS = 1500;    // lowering the body for REST at speed 3
static const uint16_t QC_ATTACH_GAP_MS = 120;
static const uint16_t QC_TICK_MS = 20;      // motion update period (one servo frame)
static const float QC_MAX_DEG_PER_MS = 0.3f; // 3 degrees per 10 ms
static const uint8_t QC_LIFT_MM = 20;
static const uint8_t QC_STEP_DEFAULT = 30, QC_STEP_MIN = 10, QC_STEP_MAX = 40;
static const uint8_t QC_HEIGHT_DEFAULT = 60, QC_HEIGHT_MIN = 45, QC_HEIGHT_MAX = 70;
static const uint8_t QC_SPEED_DEFAULT = 3;
static const uint8_t QC_WALK_DEFAULT = 4, QC_WALK_MAX = 20;
static const uint32_t QC_IDLE_REST_MS = 300000UL;  // 5 minutes

// Joint limits around the zero (degrees). Knee: only bends one way, up to 150 degrees.
static const float QC_LIM_HIP1 = 40.0f;
static const float QC_LIM_HIP2 = 80.0f;
static const float QC_LIM_KNEE = 150.0f;
static const float QC_REACH_MARGIN = 2.0f;  // feet stay this far inside the fully stretched leg
static const float QC_REACH_MIN = 10.0f;

#endif
