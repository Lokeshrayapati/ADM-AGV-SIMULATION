import numpy as np

from config import *

# =========================================================
# TRACK GEOMETRY
# =========================================================
left_x = 0

right_x = 10

center_x = 5

radius = 5

top_y = 60

bottom_y = 5

left_lane = [

    (left_x, y)

    for y in np.linspace(
        bottom_y,
        top_y,
        300
    )
]

top_arc = [

    (
        center_x + radius*np.cos(t),

        top_y + radius*np.sin(t)
    )

    for t in np.linspace(
        np.pi,
        0,
        300
    )
]

right_lane = [

    (right_x, y)

    for y in np.linspace(
        top_y,
        bottom_y,
        300
    )
]

bottom_arc = [

    (
        center_x + radius*np.cos(t),

        bottom_y - radius*np.sin(t)
    )

    for t in np.linspace(
        0,
        np.pi,
        300
    )
]

track = np.array(

    left_lane +
    top_arc +
    right_lane +
    bottom_arc

) * SCALE

TRACK_LEN = len(track)

# =========================================================
# HELPERS
# =========================================================
def nearest_loop_index(point):

    d = np.linalg.norm(
        track - np.array(point),
        axis=1
    )

    return int(np.argmin(d))

def to_visible(pt):

    x, y = pt

    return y, -x

def from_visible(vx, vy):

    return -vy, vx

# =========================================================
# STATIONS
# =========================================================
LOADING_IDX = 80

UNLOADING_IDX = 200

# =========================================================
# CHARGERS
# =========================================================
C1_VX = 23

C2_VX = 14

C3_VX = 8

CHARGER_LOOP_VY = -24

chargers = [

    from_visible(C1_VX, CHARGER_LOOP_VY),

    from_visible(C2_VX, CHARGER_LOOP_VY),

    from_visible(C3_VX, CHARGER_LOOP_VY)
]

# =========================================================
# SHORTCUTS
# =========================================================
def build_shortcut(
    x1,
    y1,
    x2,
    y2,
    curve=6,
    points=120
):

    t = np.linspace(0,1,points)

    x = (
        (1-t)**2 * x1 +
        2*(1-t)*t*((x1+x2)/2 + curve) +
        t**2 * x2
    )

    y = (
        (1-t)**2 * y1 +
        2*(1-t)*t*((y1+y2)/2) +
        t**2 * y2
    )

    return np.column_stack((x,y))

left_shortcuts = [

    build_shortcut(
        18,
        -18,
        35,
        -2,
        curve=-6
    ),

    build_shortcut(
        28,
        -18,
        45,
        -2,
        curve=-6
    )
]

right_shortcuts = [

    build_shortcut(
        108,
        -2,
        125,
        -18,
        curve=6
    ),

    build_shortcut(
        118,
        -2,
        135,
        -18,
        curve=6
    )
]