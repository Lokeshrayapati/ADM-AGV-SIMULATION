import numpy as np
import matplotlib.pyplot as plt

from matplotlib.animation import FuncAnimation
from matplotlib import gridspec

from config import *

from track import *

from agv import AGV

from ui import ICartArtist

import simulation as sim

# =========================================================
# INITIAL AGVS
# =========================================================
start = nearest_loop_index(

    chargers[2]
)

agvs = [

    AGV(
        start,
        "#ef4444",
        "AGV-1"
    ),

    AGV(
        (start + 80) % TRACK_LEN,
        "#22c55e",
        "AGV-2"
    ),

    AGV(
        (start + 160) % TRACK_LEN,
        "#3b82f6",
        "AGV-3"
    )
]

# =========================================================
# FIGURE
# =========================================================
fig = plt.figure(

    figsize=(18,10),

    facecolor="#f3f4f6"
)

gs = gridspec.GridSpec(

    2,
    3,

    height_ratios=[2.0,1.1],

    width_ratios=[1.7,1.2,1.1],

    hspace=0.24,

    wspace=0.18
)

ax_track = fig.add_subplot(gs[0,:2])

ax_kpi = fig.add_subplot(gs[0,2])

ax_tasks = fig.add_subplot(gs[1,0])

ax_battery = fig.add_subplot(gs[1,1])

ax_agv = fig.add_subplot(gs[1,2])

# =========================================================
# TRACK
# =========================================================
ax_track.plot(

    track[:,1],

    -track[:,0],

    color="#1e293b",

    linewidth=6
)

for sc in left_shortcuts:

    ax_track.plot(

        sc[:,0],

        sc[:,1],

        color="#7c3aed",

        linewidth=4
    )

for sc in right_shortcuts:

    ax_track.plot(

        sc[:,0],

        sc[:,1],

        color="#7c3aed",

        linewidth=4
    )

# =========================================================
# CHARGERS
# =========================================================
for i, (x,y) in enumerate(chargers):

    ax_track.scatter(

        y,

        -x,

        color="#ef4444",

        s=180
    )

    ax_track.text(

        y,

        -x - 7,

        f"C{i+1}",

        ha="center",

        fontsize=14,

        weight="bold"
    )

# =========================================================
# STATIONS
# =========================================================
lx, ly = track[LOADING_IDX]

ux, uy = track[UNLOADING_IDX]

ax_track.scatter(

    ly,

    -lx,

    color="#2563eb",

    s=180
)

ax_track.text(

    ly,

    -lx + 8,

    "Loading",

    ha="center",

    fontsize=14,

    weight="bold"
)

ax_track.scatter(

    uy,

    -ux,

    color="#16a34a",

    s=180
)

ax_track.text(

    uy,

    -ux + 8,

    "Unloading",

    ha="center",

    fontsize=14,

    weight="bold"
)

# =========================================================
# DRAW AGVS
# =========================================================
for agv in agvs:

    x, y = agv.position()

    cart = ICartArtist(

        ax_track,

        y,

        -x,

        agv.color
    )

    txt = ax_track.text(

        y,

        -x + 11,

        f"{int(agv.battery)}%",

        ha="center",

        fontsize=12,

        weight="bold"
    )

    agv.cart = cart

    agv.text = txt

# =========================================================
# TRACK PANEL
# =========================================================
ax_track.set_aspect("equal")

ax_track.axis("off")

ax_track.set_xlim(-35,145)

ax_track.set_ylim(-45,25)

# =========================================================
# TITLE
# =========================================================
fig.suptitle(

    "Multi-AGV Smart Routing and Charging Optimization System",

    fontsize=24,

    fontweight="bold",

    y=0.97
)

plt.subplots_adjust(top=0.90)

# =========================================================
# KPI
# =========================================================
ax_kpi.axis("off")

# =========================================================
# TASK GRAPH
# =========================================================
task_bars = ax_tasks.bar(

    ["Remaining","Progress","Completed"],

    [TOTAL_TASKS,0,0],

    color=["gray","orange","green"]
)

ax_tasks.set_title("Task Distribution")

# =========================================================
# BATTERY GRAPH
# =========================================================
battery_lines = []

for agv in agvs:

    line, = ax_battery.plot(

        [],

        [],

        linewidth=3,

        label=agv.name,

        color=agv.color
    )

    battery_lines.append(line)

ax_battery.set_xlim(0,300)

ax_battery.set_ylim(0,100)

ax_battery.set_title("Battery Trend")

ax_battery.legend()

# =========================================================
# STATUS GRAPH
# =========================================================
status_bars = ax_agv.barh(

    range(len(agvs)),

    [agv.battery for agv in agvs],

    color=[agv.color for agv in agvs]
)

ax_agv.set_yticks(range(len(agvs)))

ax_agv.set_yticklabels(

    [agv.name for agv in agvs]
)

ax_agv.set_xlim(0,100)

ax_agv.set_title("AGV Live Status")

# =========================================================
# UPDATE
# =========================================================
def update(frame):

    sim.sim_time_sec += SIM_SECONDS_PER_STEP

    sim.real_elapsed_sec += (

        FRAME_INTERVAL_MS / 1000
    )

    for agv in agvs:

        sim.step_agv(agv, agvs)

    for agv in agvs:

        x, y = agv.position()

        agv.cart.set_center(

            y,

            -x
        )

        agv.text.set_position(

            (y,-x+11)
        )

        agv.text.set_text(

            f"{int(max(0,agv.battery))}%"
        )

    avg_battery = np.mean(

        [agv.battery for agv in agvs]
    )

    total_wait = np.mean(

        [agv.wait_time for agv in agvs]
    )

    throughput = (

        sim.tasks_completed /

        max(sim.sim_time_sec,1)

    ) * 3600

    efficiency = max(

        0,

        min(

            100,

            (
                (sim.tasks_completed * 4)

                +

                avg_battery

                -

                (total_wait * 0.03)
            )
        )
    )

    ax_kpi.clear()

    ax_kpi.axis("off")

    ax_kpi.text(
        0,
        0.95,
        f"AGVs: {len(agvs)}",
        fontsize=18,
        weight="bold"
    )

    ax_kpi.text(
        0,
        0.82,
        f"Sim Speed: {sim.current_sim_speed():.1f}x",
        fontsize=18,
        weight="bold"
    )

    ax_kpi.text(
        0,
        0.69,
        f"Tasks Done: {sim.tasks_completed}",
        fontsize=18,
        weight="bold"
    )

    ax_kpi.text(
        0,
        0.56,
        f"Tasks Left: {sim.tasks_remaining}",
        fontsize=18,
        weight="bold"
    )

    ax_kpi.text(
        0,
        0.43,
        f"Avg Battery: {avg_battery:.1f}%",
        fontsize=18,
        weight="bold"
    )

    ax_kpi.text(
        0,
        0.30,
        f"Charging Sessions: {sum(a.charge_count for a in agvs)}",
        fontsize=18,
        weight="bold"
    )

    ax_kpi.text(
        0,
        0.17,
        f"Efficiency: {efficiency:.1f}%",
        fontsize=18,
        weight="bold"
    )

    ax_kpi.text(
        0,
        0.04,
        f"Throughput/hr: {throughput:.1f}",
        fontsize=18,
        weight="bold"
    )

    vals = [

        sim.tasks_remaining,

        sim.tasks_in_progress,

        sim.tasks_completed
    ]

    for rect,val in zip(task_bars,vals):

        rect.set_height(val)

    sim.time_history.append(

        sim.sim_time_sec
    )

    for i, agv in enumerate(agvs):

        sim.battery_histories[i].append(

            max(0,agv.battery)
        )

        battery_lines[i].set_data(

            sim.time_history,

            sim.battery_histories[i]
        )

    if sim.sim_time_sec > ax_battery.get_xlim()[1]:

        ax_battery.set_xlim(

            0,

            sim.sim_time_sec + 120
        )

    for i, agv in enumerate(agvs):

        status_bars[i].set_width(

            max(0,agv.battery)
        )

ani = FuncAnimation(

    fig,

    update,

    interval=FRAME_INTERVAL_MS,

    blit=False
)

plt.show()