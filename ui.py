from matplotlib.patches import (
    FancyBboxPatch,
    Circle,
    Rectangle
)

class ICartArtist:

    def __init__(
        self,
        ax,
        x,
        y,
        accent_color
    ):

        self.w = 5.8

        self.h = 3.4

        self.body = FancyBboxPatch(

            (
                x - self.w/2,
                y - self.h/2
            ),

            self.w,

            self.h,

            boxstyle="round,pad=0.02,rounding_size=0.7",

            facecolor="#374151",

            edgecolor="#111827",

            linewidth=1.5,

            zorder=7
        )

        ax.add_patch(self.body)

        self.accent = Rectangle(

            (
                x - self.w*0.42,
                y - self.h*0.44
            ),

            self.w*0.84,

            self.h*0.12,

            facecolor=accent_color,

            edgecolor=accent_color,

            zorder=8
        )

        ax.add_patch(self.accent)

        self.sensor = Circle(

            (x, y),

            0.18,

            color="#d1d5db",

            zorder=9
        )

        ax.add_patch(self.sensor)

    def set_center(
        self,
        x,
        y
    ):

        self.body.set_x(
            x - self.w/2
        )

        self.body.set_y(
            y - self.h/2
        )

        self.accent.set_x(
            x - self.w*0.42
        )

        self.accent.set_y(
            y - self.h*0.44
        )

        self.sensor.center = (
            x,
            y
        )

    def artists(self):

        return [

            self.body,

            self.accent,

            self.sensor
        ]