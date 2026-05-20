from config import *
from track import *

def safe_to_move(agv, agvs):

    for other in agvs:

        if other is agv:
            continue

        gap = (
            other.s - agv.s
        ) % TRACK_LEN

        if 0 < gap < SAFE_DISTANCE:
            return False

    return True

def step_agv(agv, agvs, tasks):

    # ============================================
    # DEAD BATTERY
    # ============================================
    if agv.battery <= 0:

        agv.battery = 0

        agv.state = "STOPPED"

        return

    # ============================================
    # CHARGING
    # ============================================
    if agv.state == "CHARGING":

        agv.battery += 0.8

        if agv.battery >= 90:

            agv.battery = 90

            agv.state = "MOVE"

            agv.charge_count += 1

        return

    # ============================================
    # COLLISION AVOIDANCE
    # ============================================
    if not safe_to_move(agv, agvs):

        agv.wait_time += 1

        return

    # ============================================
    # MOVEMENT
    # ============================================
    agv.prev_s = agv.s

    agv.s = (
        agv.s + AGV_SPEED
    ) % TRACK_LEN

    agv.battery -= BATTERY_DRAIN

    idx = int(agv.s)

    # ============================================
    # LOADING
    # ============================================
    if (
        abs(idx - LOADING_IDX) < 4
        and
        not agv.has_task
        and
        tasks["remaining"] > 0
    ):

        agv.has_task = True

        tasks["remaining"] -= 1

        tasks["progress"] += 1

    # ============================================
    # UNLOADING
    # ============================================
    if (
        abs(idx - UNLOADING_IDX) < 4
        and
        agv.has_task
    ):

        agv.has_task = False

        tasks["progress"] -= 1

        tasks["completed"] += 1

    # ============================================
    # SHORTCUT MODE
    # ============================================
    if agv.battery < 60 and not agv.shortcut_mode:

        agv.shortcut_mode = True

        agv.state = "SHORTCUT"

        agv.s = (agv.s + 60) % TRACK_LEN

    # ============================================
    # CHARGING
    # ============================================
    if agv.battery < 30:

        agv.state = "CHARGING"