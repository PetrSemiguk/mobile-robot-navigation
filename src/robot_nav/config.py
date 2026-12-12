"""Tunable parameters for mapping, planning and motion control.

All distances are in metres, angles in radians, angular rates in rad/s.
"""

# --- Occupancy grid / scene scan -------------------------------------------
RESOLUTION = 0.05            # grid cell size
MAP_MARGIN = 0.6             # free border added around the scanned scene
ROBOT_RADIUS_DEFAULT = 0.30  # used if the robot bbox cannot be read
INFLATE_EXTRA = 0.05         # safety margin added to the robot radius
Z_BAND = (0.04, 1.2)         # height slice that counts as an obstacle
BIG_FOOTPRINT_FRAC = 0.45    # skip bbox-fallback shapes covering > 45 % of map

# --- Path following ----------------------------------------------------------
LOOKAHEAD = 0.40             # look-ahead distance L_a
WAYPOINT_TOL = 0.14          # goal tolerance
TURN_IN_PLACE = 1.00         # heading error that triggers turn-in-place
TURN_RESUME = 0.35           # heading error that releases turn-in-place
K_HEADING = 2.4              # proportional heading gain
W_CMD_MAX = 3.0              # turn command saturation

# --- Reactive safety -------------------------------------------------------
OBSTACLE_SLOW_DIST = 0.55    # front sensor: start scaling speed down
OBSTACLE_STOP_DIST = 0.22    # front sensor: stop / treat as blockage
STUCK_TIME = 3.0             # stuck watchdog window
STUCK_DISP = 0.06            # minimum displacement inside that window
MAX_REPLANS = 4              # abort after this many fruitless re-plans

# --- Loop --------------------------------------------------------------------
CONTROL_PERIOD_MS = 33       # ~30 Hz sense-decide-act loop
