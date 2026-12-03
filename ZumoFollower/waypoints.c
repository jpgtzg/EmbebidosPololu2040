// waypoints.c - the route, in the camera frame (cm, degrees; theta 0 = +x,
// 90 = +y). Recorded with WaypointRecorder: each point is the mean pose of the
// robot marker over ~1 s with the robot placed on the waypoint. U-turns are
// entry, apex (mid) and exit; 90 degree corners are entry and exit.
#include "waypoints.h"

// Position recorded from the camera; the heading is the diagonal (135), which the
// arc geometry in circle.c assumes.
const pose_t GRAY_START = {54.1f, -110.0f, 135.0f};

const waypoint_t WAYPOINTS[WP_COUNT] = {
    // id    x        y        theta    kind
    { 1,   -37.5f,   100.9f,    95.5f, WP_U_ENTRY   },  // START / FINAL: top-left, left straight (up)
    { 2,   -33.2f,   114.0f,     1.1f, WP_U_MID     },  // top U apex
    { 3,   -21.9f,   109.7f,   -87.0f, WP_U_EXIT    },  // end of top U, going down
    { 4,   -22.5f,    39.8f,   -86.3f, WP_U_ENTRY   },  // bottom U entry
    { 5,   -19.8f,    28.0f,     0.2f, WP_U_MID     },  // bottom U apex
    { 6,    -7.7f,    33.2f,    91.7f, WP_U_EXIT    },  // bottom U exit, going up
    { 7,    -7.8f,   103.4f,    89.4f, WP_U_ENTRY   },
    { 8,    -4.9f,   114.0f,     1.0f, WP_U_MID     },
    { 9,     6.7f,   110.1f,   -89.6f, WP_U_EXIT    },
    {10,     7.2f,    39.7f,   -88.5f, WP_U_ENTRY   },
    {11,     9.9f,    27.7f,    -0.5f, WP_U_MID     },
    {12,    22.3f,    34.2f,    91.9f, WP_U_EXIT    },
    {13,    21.5f,   102.6f,    91.9f, WP_U_ENTRY   },
    {14,    24.2f,   113.5f,     2.7f, WP_U_MID     },
    {15,    38.3f,   110.0f,   -92.3f, WP_U_EXIT    },
    {16,    36.9f,    22.3f,   -89.8f, WP_C90_ENTRY },  // bottom-right corner (-90 -> 180)
    {17,    33.1f,     9.7f,  -178.9f, WP_C90_EXIT  },
    {18,   -23.1f,    10.0f,   178.7f, WP_C90_ENTRY },  // bottom-left corner (180 -> 90)
    {19,   -38.0f,    15.5f,    91.0f, WP_C90_EXIT  },  // then up the left straight back to P1
};
