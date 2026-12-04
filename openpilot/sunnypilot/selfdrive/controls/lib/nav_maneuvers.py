"""Valhalla maneuver types (as encoded by the xlink Amap bridge), shared by nav_lane_change and route_lane_policy.

TURN_* are the turns the blinker signals (nav_lane_change, ch_lane_gate). ROUTE_* classify which side of the road the
route needs at an upcoming junction (route_lane_policy), so they are wider and are not the same sets.
"""
TURN_RIGHT, TURN_LEFT = (10, 11, 12), (13, 14, 15)  # right/sharp right/U-turn right, U-turn/sharp left/left
EXIT_RIGHT, EXIT_LEFT = (9, 18, 20, 23), (16, 19, 21, 24)  # slight / ramp / exit / stay right, and the left ones (NavSideLaneChange)

ROUTE_LEFT = frozenset((6, 13, 14, 15, 16, 19, 21, 24, 38))
ROUTE_RIGHT = frozenset((5, 9, 10, 11, 12, 18, 20, 23, 37))
ROUTE_NEUTRAL_JUNCTION = frozenset((4, 17, 22, 25, 26, 27))
ROUTE_ALL_JUNCTIONS = ROUTE_LEFT | ROUTE_RIGHT | ROUTE_NEUTRAL_JUNCTION
