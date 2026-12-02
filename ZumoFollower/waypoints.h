// waypoints.h - Part B: waypoint table (x, y, theta) in the camera frame
#pragma once
#include <stdint.h>
#include <stdbool.h>

typedef struct { float x_cm, y_cm, theta_deg; } pose_t;   // camera measurement

typedef enum {
    WP_STRAIGHT   = 0,  // plain waypoint on a straight
    WP_U_ENTRY    = 1,  // start of a 180 deg semicircle
    WP_U_EXIT     = 2,  // end of a 180 deg semicircle
    WP_C90_ENTRY  = 3,  // start of a 90 deg corner
    WP_C90_EXIT   = 4,  // end of a 90 deg corner
    WP_U_MID      = 5   // apex of a 180 deg semicircle, between U_ENTRY and U_EXIT
} wp_kind_t;

typedef struct {
    uint8_t   id;          // P1..P19
    float     x_cm, y_cm;  // position over the track line
    float     theta_deg;   // desired heading, (-180, 180], 0 = +x, 90 = +y
    wp_kind_t kind;
} waypoint_t;

#define WP_COUNT 19
extern const waypoint_t WAYPOINTS[WP_COUNT];

// Where the gray-circle run starts: on the diagonal of the white corner, facing
// out. The route modes start at WAYPOINTS[WP_FINAL_IDX].
extern const pose_t GRAY_START;

// Route order: P1 -> P2 -> ... -> P19, then back to P1 to close the lap.
#define WP_FINAL_IDX  0    // P1
