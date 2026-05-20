import numpy as np

from config import *
from track import *

tasks_remaining = TOTAL_TASKS

tasks_in_progress = 0

tasks_completed = 0

sim_time_sec = 0.0

real_elapsed_sec = 0.0

time_history = []

battery_histories = [

    [],
    [],
    []
]

charger_busy = [

    False,
    False,
    False
]

def current_sim_speed():

    if real_elapsed_sec <= 0:

        return 0.0

    return (

        sim_time_sec /

        real_elapsed_sec
    )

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

def step_agv(agv, agvs):

    global tasks_remaining
    global tasks_in_progress
    global tasks_completed

    if agv.battery <= 0:

        agv.battery = 0

        agv.state = "STOPPED"

        return

    if agv.state == "CHARGING":

        cid = agv.target_charger

        agv.battery = min(

            100,

            agv.battery + CHARGE_RATE[cid]
        )

        if agv.battery >= CHARGE_TARGET[cid]:

            charger_busy[cid] = False

            agv.target_charger = None

            agv.charge_count += 1

            agv.state = "MOVE"

        return

    if not safe_to_move(agv, agvs):

        agv.wait_time += SIM_SECONDS_PER_STEP

        return

    agv.prev_s = agv.s

    agv.s = (

        agv.s + AGV_SPEED

    ) % TRACK_LEN

    agv.battery -= BATTERY_DRAIN

    idx = int(agv.s)

    if (

        abs(idx - LOADING_IDX) < 4

        and

        not agv.has_task

        and

        tasks_remaining > 0
    ):

        agv.has_task = True

        tasks_remaining -= 1

        tasks_in_progress += 1

    if (

        abs(idx - UNLOADING_IDX) < 4

        and

        agv.has_task
    ):

        agv.has_task = False

        tasks_in_progress -= 1

        tasks_completed += 1

    if agv.battery < 30:

        for cid in range(3):

            if not charger_busy[cid]:

                charger_busy[cid] = True

                agv.target_charger = cid

                agv.state = "CHARGING"

                break