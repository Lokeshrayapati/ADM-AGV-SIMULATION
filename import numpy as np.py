import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib import gridspec
from matplotlib.patches import FancyBboxPatch, Circle, Rectangle

# =========================================================
# PARAMETERS
# =========================================================
SCALE = 2.0
AGV_SPEED = 1.0
BATTERY_DRAIN = 0.05
SAFE_DISTANCE = 22

FRAME_INTERVAL_MS = 60
SIM_SECONDS_PER_STEP = 1.0

TOTAL_TASKS = 24
LOADING_STOP_TIME = 25
UNLOADING_STOP_TIME = 25

CHARGE_TARGET = {0: 90, 1: 90, 2: 90}
CHARGE_RATE = {0: 0.9, 1: 1.0, 2: 1.2}

BATTERY_MARGIN = 8.0

# =========================================================
# TRACK GEOMETRY
# =========================================================
left_x, right_x = 0, 10
center_x, radius = 5, 5
top_y, bottom_y = 60, 5

left_lane = [(left_x, y) for y in np.linspace(bottom_y, top_y, 300)]
top_arc = [(center_x + radius * np.cos(t), top_y + radius * np.sin(t))
           for t in np.linspace(np.pi, 0, 300)]
right_lane = [(right_x, y) for y in np.linspace(top_y, bottom_y, 300)]
bottom_arc = [(center_x + radius * np.cos(t), bottom_y - radius * np.sin(t))
              for t in np.linspace(0, np.pi, 300)]

track = np.array(left_lane + top_arc + right_lane + bottom_arc) * SCALE
TRACK_LEN = len(track)

def nearest_loop_index(point):
    d = np.linalg.norm(track - np.array(point), axis=1)
    return int(np.argmin(d))

def to_visible(pt):
    x, y = pt
    return y, -x

def from_visible(vx, vy):
    return -vy, vx

def nearest_loop_index_visible(vx, vy):
    return nearest_loop_index(from_visible(vx, vy))

# =========================================================
# STATIONS
# =========================================================
LOADING_IDX = 80
UNLOADING_IDX = 200

# =========================================================
# CHARGER POSITIONS
# =========================================================
C1_VX = 23
C2_VX = 14
C3_VX = 8

CHARGER_LOOP_VY = -24
CHARGER_ENTRY_VY = -20

chargers = [
    from_visible(C1_VX, CHARGER_LOOP_VY),  # C1
    from_visible(C2_VX, CHARGER_LOOP_VY),  # C2
    from_visible(C3_VX, CHARGER_LOOP_VY)   # C3
]

charger_entry_visible = [
    (C1_VX, CHARGER_ENTRY_VY),
    (C2_VX, CHARGER_ENTRY_VY),
    (C3_VX, CHARGER_ENTRY_VY)
]
charger_entry_idx = [nearest_loop_index_visible(vx, vy) for vx, vy in charger_entry_visible]

def build_connector_path_visible(vx, vy0, vy1, n=30):
    pts = []
    for t in np.linspace(0, 1, n):
        x = vx
        y = vy0 + (vy1 - vy0) * t
        pts.append(from_visible(x, y))
    return pts

charger_bays = [
    build_connector_path_visible(C1_VX, CHARGER_ENTRY_VY, CHARGER_LOOP_VY),
    build_connector_path_visible(C2_VX, CHARGER_ENTRY_VY, CHARGER_LOOP_VY),
    build_connector_path_visible(C3_VX, CHARGER_ENTRY_VY, CHARGER_LOOP_VY),
]

charger_busy = [False, False, False]
charger_reserved_by = [None, None, None]

# =========================================================
# LEFT SHORTCUTS (after charging at C1/C2)
# =========================================================
def build_left_shortcut_visible(x_center, bow=2.5, n=160):
    pts = []
    for t in np.linspace(0, 1, n):
        vx = x_center + bow * np.sin(np.pi * t)
        vy = CHARGER_ENTRY_VY + (0 - CHARGER_ENTRY_VY) * t
        pts.append(from_visible(vx, vy))
    return pts

left_shortcuts = [
    build_left_shortcut_visible(C2_VX),  # near C2
    build_left_shortcut_visible(C1_VX),  # near C1
]
left_shortcut_busy = [False, False]

left_entry_idx = [
    nearest_loop_index_visible(C2_VX, CHARGER_ENTRY_VY),
    nearest_loop_index_visible(C1_VX, CHARGER_ENTRY_VY),
]
left_exit_idx = [
    nearest_loop_index_visible(C2_VX, 0),
    nearest_loop_index_visible(C1_VX, 0),
]

# =========================================================
# RIGHT SHORTCUTS (after unloading only)
# DYNAMICALLY positioned to the RIGHT of unloading station
# =========================================================
RIGHT_BOTTOM_VY = -20
RIGHT_TOP_VY = 0

unload_vx = track[UNLOADING_IDX][1]
RIGHT_1_VX = unload_vx + 22
RIGHT_2_VX = unload_vx + 32

def build_right_shortcut_visible(x_center, bow=2.5, n=160):
    pts = []
    for t in np.linspace(0, 1, n):
        vx = x_center + bow * np.sin(np.pi * t)
        vy = RIGHT_TOP_VY + (RIGHT_BOTTOM_VY - RIGHT_TOP_VY) * t
        pts.append(from_visible(vx, vy))
    return pts

right_shortcuts = [
    build_right_shortcut_visible(RIGHT_1_VX),
    build_right_shortcut_visible(RIGHT_2_VX),
]
right_shortcut_busy = [False, False]

right_entry_idx = [
    nearest_loop_index_visible(RIGHT_1_VX, RIGHT_TOP_VY),
    nearest_loop_index_visible(RIGHT_2_VX, RIGHT_TOP_VY),
]
right_exit_idx = [
    nearest_loop_index_visible(RIGHT_1_VX, RIGHT_BOTTOM_VY),
    nearest_loop_index_visible(RIGHT_2_VX, RIGHT_BOTTOM_VY),
]

# =========================================================
# GLOBAL SYSTEM STATE
# =========================================================
tasks_remaining = TOTAL_TASKS
tasks_in_progress = 0
tasks_completed = 0

sim_time_sec = 0.0
real_elapsed_sec = 0.0

time_history = []
battery_histories = [[], [], []]

# =========================================================
# HELPERS
# =========================================================
def format_hms(seconds):
    seconds = max(0, int(seconds))
    h = seconds // 3600
    m = (seconds % 3600) // 60
    s = seconds % 60
    return f"{h:02d}:{m:02d}:{s:02d}"

def current_sim_speed():
    if real_elapsed_sec <= 0:
        return 0.0
    return sim_time_sec / real_elapsed_sec

def safe_to_move(agv):
    loop_states = {"MOVE", "TO_CHARGER", "TO_LEFT_SHORTCUT", "TO_RIGHT_SHORTCUT"}
    if agv.state not in loop_states:
        return True

    for other in agvs:
        if other is agv:
            continue
        if other.state not in loop_states:
            continue

        gap = (other.s - agv.s) % TRACK_LEN
        if 0 < gap < SAFE_DISTANCE:
            return False
    return True

def primary_charger_from_battery(battery):
    if battery <= 26:
        return 0
    elif battery <= 45:
        return 1
    else:
        return 2

def charger_preference_order(battery):
    primary = primary_charger_from_battery(battery)
    if primary == 0:
        return [0, 1, 2]
    elif primary == 1:
        return [1, 0, 2]
    else:
        return [2, 1, 0]

def battery_needed_to_reach(idx, target_idx):
    dist = (target_idx - idx) % TRACK_LEN
    return dist * BATTERY_DRAIN + BATTERY_MARGIN

def assign_best_charger(agv):
    idx = int(agv.s)
    prefs = charger_preference_order(agv.battery)
    candidates = []

    for cid in prefs:
        if charger_busy[cid]:
            continue
        if charger_reserved_by[cid] is not None and charger_reserved_by[cid] is not agv:
            continue

        needed = battery_needed_to_reach(idx, charger_entry_idx[cid])
        reachable = agv.battery >= needed
        pref_rank = prefs.index(cid)
        dist = (charger_entry_idx[cid] - idx) % TRACK_LEN

        score = pref_rank * 1000 + dist + (0 if reachable else 100000)
        candidates.append((score, cid))

    if not candidates:
        return None

    candidates.sort(key=lambda x: x[0])
    chosen = candidates[0][1]
    charger_reserved_by[chosen] = agv
    return chosen

def needs_emergency_charge(agv):
    idx = int(agv.s)
    reqs = [battery_needed_to_reach(idx, charger_entry_idx[cid]) for cid in range(3)]
    return agv.battery <= min(reqs)

def choose_left_shortcut_for_charger(charger_id):
    if charger_id == 1:
        return 0
    if charger_id == 0:
        return 1
    return None

def choose_right_shortcut(agv):
    idx = int(agv.s)
    candidates = []
    for i, entry in enumerate(right_entry_idx):
        if right_shortcut_busy[i]:
            continue
        dist = (entry - idx) % TRACK_LEN
        candidates.append((dist, i))
    if not candidates:
        return None
    candidates.sort(key=lambda x: x[0])
    return candidates[0][1]

# =========================================================
# ICART DRAWING
# =========================================================
class ICartArtist:
    def __init__(self, ax, x, y, accent_color):
        self.w = 5.8
        self.h = 3.4

        self.body = FancyBboxPatch(
            (x - self.w/2, y - self.h/2),
            self.w, self.h,
            boxstyle="round,pad=0.02,rounding_size=0.7",
            facecolor="#3a3a3a",
            edgecolor="#111111",
            linewidth=1.5,
            zorder=7
        )
        ax.add_patch(self.body)

        self.top = FancyBboxPatch(
            (x - self.w*0.28, y - self.h*0.18),
            self.w*0.56, self.h*0.36,
            boxstyle="round,pad=0.01,rounding_size=0.35",
            facecolor="#5a5a5a",
            edgecolor="#2b2b2b",
            linewidth=1.0,
            zorder=8
        )
        ax.add_patch(self.top)

        self.accent = Rectangle(
            (x - self.w*0.42, y - self.h*0.44),
            self.w*0.84, self.h*0.12,
            facecolor=accent_color,
            edgecolor=accent_color,
            zorder=8
        )
        ax.add_patch(self.accent)

        r = 0.22
        wheel_offsets = [
            (-self.w*0.34, -self.h*0.34),
            ( self.w*0.34, -self.h*0.34),
            (-self.w*0.34,  self.h*0.34),
            ( self.w*0.34,  self.h*0.34),
        ]
        self.wheels = []
        for dx, dy in wheel_offsets:
            c = Circle((x + dx, y + dy), r, color="#111111", zorder=6)
            ax.add_patch(c)
            self.wheels.append(c)

        self.sensor = Circle((x, y), 0.18, color="#cfcfcf", zorder=9)
        ax.add_patch(self.sensor)

    def set_center(self, x, y):
        self.body.set_x(x - self.w/2)
        self.body.set_y(y - self.h/2)

        self.top.set_x(x - self.w*0.28)
        self.top.set_y(y - self.h*0.18)

        self.accent.set_x(x - self.w*0.42)
        self.accent.set_y(y - self.h*0.44)

        wheel_offsets = [
            (-self.w*0.34, -self.h*0.34),
            ( self.w*0.34, -self.h*0.34),
            (-self.w*0.34,  self.h*0.34),
            ( self.w*0.34,  self.h*0.34),
        ]
        for wheel, (dx, dy) in zip(self.wheels, wheel_offsets):
            wheel.center = (x + dx, y + dy)

        self.sensor.center = (x, y)

    def artists(self):
        return [self.body, self.top, self.accent, *self.wheels, self.sensor]

# =========================================================
# AGV CLASS
# =========================================================
class AGV:
    def __init__(self, start, color, name):
        self.s = float(start)
        self.prev_s = float(start)

        self.color = color
        self.name = name
        self.battery = 90.0

        self.state = "MOVE"
        self.stop_timer = 0

        self.target_charger = None
        self.target_idx = None
        self.bay_pos = 0

        self.shortcut_i = None
        self.sc_pos = 0

        self.has_task = False
        self.just_unloaded = False

        self.distance = 0.0
        self.loops = 0
        self.load_count = 0
        self.unload_count = 0
        self.charge_count = 0
        self.wait_time = 0.0
        self.move_time = 0.0
        self.charge_time = 0.0
        self.right_shortcut_count = 0
        self.left_shortcut_count = 0

    def position(self):
        if self.state == "LEFT_SHORTCUT":
            return left_shortcuts[self.shortcut_i][self.sc_pos]
        if self.state == "RIGHT_SHORTCUT":
            return right_shortcuts[self.shortcut_i][self.sc_pos]
        if self.state == "BAY_TO_CHARGER":
            return charger_bays[self.target_charger][self.bay_pos]
        if self.state == "CHARGING":
            return chargers[self.target_charger]
        if self.state == "BAY_TO_LOOP":
            path = list(reversed(charger_bays[self.target_charger]))
            return path[self.bay_pos]
        return track[int(self.s) % TRACK_LEN]

    def state_label(self):
        label_map = {
            "MOVE": "Moving",
            "TO_CHARGER": "To Charger",
            "BAY_TO_CHARGER": "Entering Bay",
            "CHARGING": "Charging",
            "BAY_TO_LOOP": "Leaving Bay",
            "TO_LEFT_SHORTCUT": "To Left Shortcut",
            "LEFT_SHORTCUT": "On Left Shortcut",
            "TO_RIGHT_SHORTCUT": "To Right Shortcut",
            "RIGHT_SHORTCUT": "On Right Shortcut",
            "STOPPED": "Stopped"
        }
        return label_map.get(self.state, self.state)

# =========================================================
# STEP LOGIC
# =========================================================
def step_agv(agv):
    global tasks_remaining, tasks_in_progress, tasks_completed

    if agv.battery <= 0:
        agv.battery = 0
        agv.state = "STOPPED"
        return

    if agv.state == "CHARGING":
        cid = agv.target_charger
        agv.battery = min(100, agv.battery + CHARGE_RATE[cid])
        agv.charge_time += SIM_SECONDS_PER_STEP
        if agv.battery >= CHARGE_TARGET[cid]:
            agv.charge_count += 1
            agv.state = "BAY_TO_LOOP"
            agv.bay_pos = 0
        return

    if agv.state == "BAY_TO_LOOP":
        agv.bay_pos += 1
        if agv.bay_pos >= len(charger_bays[agv.target_charger]):
            cid = agv.target_charger
            charger_busy[cid] = False
            charger_reserved_by[cid] = None

            agv.s = float(charger_entry_idx[cid])
            agv.bay_pos = 0

            if cid in [0, 1]:
                sc = choose_left_shortcut_for_charger(cid)
                if sc is not None and not left_shortcut_busy[sc]:
                    left_shortcut_busy[sc] = True
                    agv.shortcut_i = sc
                    agv.state = "TO_LEFT_SHORTCUT"
                else:
                    agv.state = "MOVE"
            else:
                agv.state = "MOVE"

            agv.target_charger = None
            agv.target_idx = None
        return

    if agv.state == "BAY_TO_CHARGER":
        agv.bay_pos += 1
        if agv.bay_pos >= len(charger_bays[agv.target_charger]):
            charger_busy[agv.target_charger] = True
            agv.state = "CHARGING"
            agv.bay_pos = 0
        return

    if agv.state == "RIGHT_SHORTCUT":
        agv.sc_pos += 1
        if agv.sc_pos >= len(right_shortcuts[agv.shortcut_i]):
            right_shortcut_busy[agv.shortcut_i] = False
            agv.s = float(right_exit_idx[agv.shortcut_i])
            agv.shortcut_i = None
            agv.sc_pos = 0

            chosen = assign_best_charger(agv)
            if chosen is not None:
                agv.target_charger = chosen
                agv.target_idx = charger_entry_idx[chosen]
                agv.state = "TO_CHARGER"
            else:
                agv.state = "MOVE"
        return

    if agv.state == "LEFT_SHORTCUT":
        agv.sc_pos += 1
        if agv.sc_pos >= len(left_shortcuts[agv.shortcut_i]):
            left_shortcut_busy[agv.shortcut_i] = False
            agv.s = float(left_exit_idx[agv.shortcut_i])
            agv.shortcut_i = None
            agv.sc_pos = 0
            agv.state = "MOVE"
        return

    if agv.state == "TO_RIGHT_SHORTCUT":
        if not safe_to_move(agv):
            agv.wait_time += SIM_SECONDS_PER_STEP
            return

        agv.prev_s = agv.s
        agv.s = (agv.s + AGV_SPEED) % TRACK_LEN
        agv.distance += AGV_SPEED
        agv.move_time += SIM_SECONDS_PER_STEP
        agv.battery -= BATTERY_DRAIN

        if int(agv.s) < int(agv.prev_s):
            agv.loops += 1

        if abs(int(agv.s) - right_entry_idx[agv.shortcut_i]) < 2:
            agv.state = "RIGHT_SHORTCUT"
            agv.sc_pos = 0
            agv.right_shortcut_count += 1
        return

    if agv.state == "TO_LEFT_SHORTCUT":
        if not safe_to_move(agv):
            agv.wait_time += SIM_SECONDS_PER_STEP
            return

        agv.prev_s = agv.s
        agv.s = (agv.s + AGV_SPEED) % TRACK_LEN
        agv.distance += AGV_SPEED
        agv.move_time += SIM_SECONDS_PER_STEP
        agv.battery -= BATTERY_DRAIN

        if int(agv.s) < int(agv.prev_s):
            agv.loops += 1

        if abs(int(agv.s) - left_entry_idx[agv.shortcut_i]) < 2:
            agv.state = "LEFT_SHORTCUT"
            agv.sc_pos = 0
            agv.left_shortcut_count += 1
        return

    if agv.state == "TO_CHARGER":
        if not safe_to_move(agv):
            agv.wait_time += SIM_SECONDS_PER_STEP
            return

        agv.prev_s = agv.s
        agv.s = (agv.s + AGV_SPEED) % TRACK_LEN
        agv.distance += AGV_SPEED
        agv.move_time += SIM_SECONDS_PER_STEP
        agv.battery -= BATTERY_DRAIN

        if int(agv.s) < int(agv.prev_s):
            agv.loops += 1

        if abs(int(agv.s) - agv.target_idx) < 2:
            agv.state = "BAY_TO_CHARGER"
            agv.bay_pos = 0
        return

    if agv.stop_timer > 0:
        agv.stop_timer -= 1
        agv.wait_time += SIM_SECONDS_PER_STEP
        return

    if not safe_to_move(agv):
        agv.wait_time += SIM_SECONDS_PER_STEP
        return

    agv.prev_s = agv.s
    agv.s = (agv.s + AGV_SPEED) % TRACK_LEN
    agv.distance += AGV_SPEED
    agv.move_time += SIM_SECONDS_PER_STEP
    agv.battery -= BATTERY_DRAIN

    if int(agv.s) < int(agv.prev_s):
        agv.loops += 1

    idx = int(agv.s)

    if agv.state == "MOVE" and agv.target_charger is None and needs_emergency_charge(agv) and not agv.has_task:
        chosen = assign_best_charger(agv)
        if chosen is not None:
            agv.target_charger = chosen
            agv.target_idx = charger_entry_idx[chosen]
            agv.state = "TO_CHARGER"
            return

    if abs(idx - LOADING_IDX) < 4 and (not agv.has_task) and tasks_remaining > 0:
        if agv.battery < 35:
            chosen = assign_best_charger(agv)
            if chosen is not None:
                agv.target_charger = chosen
                agv.target_idx = charger_entry_idx[chosen]
                agv.state = "TO_CHARGER"
                return

        agv.stop_timer = LOADING_STOP_TIME
        agv.has_task = True
        agv.load_count += 1
        tasks_remaining -= 1
        tasks_in_progress += 1
        return

    if abs(idx - UNLOADING_IDX) < 4 and agv.has_task:
        agv.stop_timer = UNLOADING_STOP_TIME
        agv.has_task = False
        agv.unload_count += 1
        tasks_in_progress -= 1
        tasks_completed += 1
        agv.just_unloaded = True
        return

    if agv.just_unloaded:
        agv.just_unloaded = False
        chosen_shortcut = choose_right_shortcut(agv)
        if chosen_shortcut is not None:
            right_shortcut_busy[chosen_shortcut] = True
            agv.shortcut_i = chosen_shortcut
            agv.state = "TO_RIGHT_SHORTCUT"
        else:
            chosen = assign_best_charger(agv)
            if chosen is not None:
                agv.target_charger = chosen
                agv.target_idx = charger_entry_idx[chosen]
                agv.state = "TO_CHARGER"
        return

# =========================================================
# INITIAL AGVS
# =========================================================
start = nearest_loop_index(chargers[2])

agvs = [
    AGV(start, "#ff3b30", "AGV-1"),
    AGV((start + 80) % TRACK_LEN, "#2ca02c", "AGV-2"),
    AGV((start + 160) % TRACK_LEN, "#2f5cff", "AGV-3"),
]

# =========================================================
# FIGURE / UI
# =========================================================
plt.rcParams.update({
    "font.size": 11,
    "axes.titlesize": 14,
    "axes.labelsize": 11
})

fig = plt.figure(figsize=(17, 10), facecolor="#f4f6fb")
gs = gridspec.GridSpec(
    2, 3,
    height_ratios=[2.2, 1.2],
    width_ratios=[1.5, 1.2, 1.1],
    hspace=0.22,
    wspace=0.18
)

ax_track = fig.add_subplot(gs[0, :2])
ax_kpi = fig.add_subplot(gs[0, 2])
ax_tasks = fig.add_subplot(gs[1, 0])
ax_battery = fig.add_subplot(gs[1, 1])
ax_agv = fig.add_subplot(gs[1, 2])

for ax in [ax_track, ax_kpi, ax_tasks, ax_battery, ax_agv]:
    ax.set_facecolor("white")

ax_track.plot(track[:, 1], -track[:, 0], color="black", linewidth=5)

for sc in left_shortcuts:
    ax_track.plot([p[1] for p in sc], [-p[0] for p in sc], color="#7b2cbf", linewidth=3)

for sc in right_shortcuts:
    ax_track.plot([p[1] for p in sc], [-p[0] for p in sc], color="#7b2cbf", linewidth=3)

for bay in charger_bays:
    ax_track.plot([p[1] for p in bay], [-p[0] for p in bay], color="#bbbbbb", linewidth=1.5, linestyle="--")

for i, (x, y) in enumerate(chargers):
    ax_track.scatter(y, -x, color="#e63946", s=140, zorder=5)
    ax_track.text(y, -x - 6.0, f"C{i+1}", ha="center", fontsize=12, weight="bold")

lx, ly = track[LOADING_IDX]
ux, uy = track[UNLOADING_IDX]

ax_track.scatter(ly, -lx, color="#1d4ed8", s=150, zorder=5)
ax_track.text(ly, -lx + 6, "Loading", ha="center", fontsize=13, weight="bold")

ax_track.scatter(uy, -ux, color="#16a34a", s=150, zorder=5)
ax_track.text(uy, -ux + 6, "Unloading", ha="center", fontsize=13, weight="bold")

for agv in agvs:
    x, y = agv.position()
    cart = ICartArtist(ax_track, y, -x, agv.color)
    txt = ax_track.text(y, -x + 6.7, f"{int(agv.battery)}%", ha="center", fontsize=12, weight="bold")
    agv.cart = cart
    agv.text = txt

ax_track.set_aspect("equal")
ax_track.axis("off")
ax_track.set_title("AGV System – 4 Shortcut Integrated Routing", fontsize=20, pad=12, weight="bold")

ax_kpi.axis("off")
kpi_texts = []
kpi_positions = [
    (0.05, 0.88), (0.55, 0.88),
    (0.05, 0.68), (0.55, 0.68),
    (0.05, 0.48), (0.55, 0.48),
    (0.05, 0.28), (0.55, 0.28)
]
kpi_labels = [
    "AGVs Present", "Simulation Speed",
    "Simulation Time", "Real Elapsed",
    "Tasks Completed", "Tasks In Progress",
    "Tasks Remaining", "Est. Remaining"
]
for (x, y), label in zip(kpi_positions, kpi_labels):
    ax_kpi.text(x, y + 0.08, label, transform=ax_kpi.transAxes,
                fontsize=10, color="#666666", weight="bold")
    t = ax_kpi.text(
        x, y, "", transform=ax_kpi.transAxes,
        fontsize=16, color="#111111", weight="bold",
        bbox=dict(boxstyle="round,pad=0.35", facecolor="#eef2ff", edgecolor="#c7d2fe")
    )
    kpi_texts.append(t)

task_bar_names = ["Remaining", "In Progress", "Completed"]
task_colors = ["#64748b", "#f59e0b", "#22c55e"]
task_bars = ax_tasks.bar(task_bar_names, [TOTAL_TASKS, 0, 0], color=task_colors, width=0.7)
ax_tasks.set_ylim(0, TOTAL_TASKS + 2)
ax_tasks.set_title("Task Status", weight="bold")
ax_tasks.grid(axis="y", alpha=0.25)

battery_lines = []
for agv in agvs:
    line, = ax_battery.plot([], [], linewidth=2.5, label=agv.name, color=agv.color)
    battery_lines.append(line)

ax_battery.set_xlim(0, 300)
ax_battery.set_ylim(0, 100)
ax_battery.set_title("Battery Trend", weight="bold")
ax_battery.set_xlabel("Simulation Time (s)")
ax_battery.set_ylabel("Battery %")
ax_battery.grid(alpha=0.25)
ax_battery.legend()

ax_agv.set_title("AGV Live Status", weight="bold")
ax_agv.set_xlim(0, 100)
ax_agv.set_ylim(-0.5, len(agvs) - 0.5)
ax_agv.set_yticks(range(len(agvs)))
ax_agv.set_yticklabels([agv.name for agv in agvs])
ax_agv.set_xlabel("Battery %")
ax_agv.grid(axis="x", alpha=0.25)

status_bars = ax_agv.barh(range(len(agvs)), [agv.battery for agv in agvs],
                          color=[agv.color for agv in agvs], alpha=0.75)
status_texts = []
for i, agv in enumerate(agvs):
    txt = ax_agv.text(2, i, "", va="center", ha="left", color="white", weight="bold", fontsize=10)
    status_texts.append(txt)

# =========================================================
# UPDATE
# =========================================================
def update(frame):
    global sim_time_sec, real_elapsed_sec

    sim_time_sec += SIM_SECONDS_PER_STEP
    real_elapsed_sec += FRAME_INTERVAL_MS / 1000.0

    for agv in agvs:
        step_agv(agv)

    for agv in agvs:
        x, y = agv.position()
        agv.cart.set_center(y, -x)
        agv.text.set_position((y, -x + 6.7))
        agv.text.set_text(f"{int(max(0, agv.battery))}%")

    completed_rate = tasks_completed / max(sim_time_sec, 1)
    est_remaining = int(tasks_remaining / completed_rate) if completed_rate > 0 else 0

    kpi_values = [
        str(len(agvs)),
        f"{current_sim_speed():.1f}x",
        format_hms(sim_time_sec),
        format_hms(real_elapsed_sec),
        str(tasks_completed),
        str(tasks_in_progress),
        str(tasks_remaining),
        format_hms(est_remaining)
    ]

    for txt, val in zip(kpi_texts, kpi_values):
        txt.set_text(val)

    task_values = [tasks_remaining, tasks_in_progress, tasks_completed]
    for rect, val in zip(task_bars, task_values):
        rect.set_height(val)

    time_history.append(sim_time_sec)
    for i, agv in enumerate(agvs):
        battery_histories[i].append(max(0, agv.battery))
        battery_lines[i].set_data(time_history, battery_histories[i])

    if sim_time_sec > ax_battery.get_xlim()[1]:
        ax_battery.set_xlim(0, sim_time_sec + 120)

    for i, agv in enumerate(agvs):
        status_bars[i].set_width(max(0, agv.battery))
        status_texts[i].set_position((2, i))
        status_texts[i].set_text(f"{int(max(0, agv.battery))}% | {agv.state_label()}")

    cart_artists = []
    for agv in agvs:
        cart_artists.extend(agv.cart.artists())

    return (
        cart_artists +
        [agv.text for agv in agvs] +
        list(task_bars) +
        battery_lines +
        list(status_bars) +
        status_texts +
        kpi_texts
    )

ani = FuncAnimation(fig, update, interval=FRAME_INTERVAL_MS, blit=False)
plt.show()