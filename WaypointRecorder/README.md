# WaypointRecorder

PC app to record waypoints from the vision stream (UDP broadcast, port 5000), the
same one the LocalPositioning Pico W receives. The PC must be on that Wi-Fi network.

    python3 waypoint_recorder.py          # real stream, marker 13
    python3 waypoint_recorder.py --fake   # synthetic poses (no camera)
    python3 send_fake.py                  # fake sender for a socket test

Put the robot on a waypoint, pick its kind, press **Record** (or Space). The pose
is averaged over the last second. **Save** writes rows in the `waypoints.c`
format; paste them into `ZumoFollower/waypoints.c` (and keep `WP_COUNT` equal to
the number of rows). Recorded rows are autosaved to `recorded_waypoints.json`.

For a 180-degree turn record three points: **U entry**, **U mid (apex)** (robot at the
middle of the turn, aligned with the line there) and **U exit**. Corners use C90
entry/exit. After pasting the rows, set `WP_COUNT` in `ZumoFollower/waypoints.h`
to the number of rows.
