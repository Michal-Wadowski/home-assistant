"""Which speed the air cleaner should run at for the living room's PM2.5.

A speed is entered when PM2.5 reaches its lower edge and left downwards only once PM2.5 falls
HYSTERESIS_UG below that edge, so a reading wobbling around an edge does not flip the fan
every minute.
"""

LEVELS = ("off", "low", "med", "high")
# Lower edge of each speed in ug/m3, in LEVELS order: off below 5, low 5-10, medium 11-16,
# high over 16. Compared after rounding, as the ranges are given in whole micrograms.
LEVEL_EDGES_UG = (0, 5, 11, 17)
HYSTERESIS_UG = 3


def whole(value):
    """Rounded half up, as the page rounds what it shows."""
    return int(value + 0.5)


def level_for(pm25):
    """The speed for this PM2.5 with no history: the highest edge it reaches."""
    pm = whole(pm25)
    return max(index for index, edge in enumerate(LEVEL_EDGES_UG) if pm >= edge)


def next_level(pm25, current):
    """The speed to run at, given PM2.5 and the speed now (a LEVELS name, or None)."""
    rising = level_for(pm25)
    if current not in LEVELS:
        return LEVELS[rising]
    held = LEVELS.index(current)
    pm = whole(pm25)
    while held > rising and pm < LEVEL_EDGES_UG[held] - HYSTERESIS_UG:
        held -= 1
    return LEVELS[max(rising, held)]
