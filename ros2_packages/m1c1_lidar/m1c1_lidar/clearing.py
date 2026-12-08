"""Conservative supplemental clearing rays for angular rebinning gaps."""

import math


MAX_SUPPORT_ANGLE = math.radians(1.6)
MAX_SURFACE_STEP_M = 0.15
CLEARANCE_MARGIN_M = 0.05


def gap_clearing_ranges(ranges, angle_increment, range_min, range_max):
    """Fill only narrow holes between consistent measured endpoints.

    The output supplies supplemental clearing rays. The original scan provides
    marking and clearing from measured returns.
    """
    count = len(ranges)
    result = [math.nan] * count
    measured = [i for i, value in enumerate(ranges) if range_min <= value < range_max]
    if len(measured) < 2 or not 0 < angle_increment <= MAX_SUPPORT_ANGLE:
        return result
    for first, last in zip(measured, measured[1:] + [measured[0] + count]):
        if last - first < 2 or (last - first) * angle_increment > MAX_SUPPORT_ANGLE:
            continue
        first_range, last_range = ranges[first], ranges[last % count]
        if abs(last_range - first_range) > MAX_SURFACE_STEP_M:
            continue
        missing = [i % count for i in range(first + 1, last)]
        if any(ranges[i] != math.inf for i in missing):
            continue
        clear_to = min(first_range, last_range) - CLEARANCE_MARGIN_M
        if clear_to >= range_min:
            for i in missing:
                result[i] = clear_to
    return result
