from track import *

class AGV:

    def __init__(
        self,
        start,
        color,
        name
    ):

        self.s = float(start)

        self.prev_s = float(start)

        self.color = color

        self.name = name

        self.battery = 90.0

        self.state = "MOVE"

        self.target_charger = None

        self.has_task = False

        self.wait_time = 0.0

        self.charge_count = 0

    def position(self):

        return track[
            int(self.s) % TRACK_LEN
        ]

    def state_label(self):

        labels = {

            "MOVE": "Moving",

            "CHARGING": "Charging",

            "STOPPED": "Stopped"
        }

        return labels.get(
            self.state,
            self.state
        )