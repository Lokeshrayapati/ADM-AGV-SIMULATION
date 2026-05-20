def to_visible(pt):

    x, y = pt

    return y, -x

def from_visible(vx, vy):

    return -vy, vx

def format_hms(seconds):

    seconds = max(0, int(seconds))

    h = seconds // 3600
    m = (seconds % 3600) // 60
    s = seconds % 60

    return f"{h:02d}:{m:02d}:{s:02d}"