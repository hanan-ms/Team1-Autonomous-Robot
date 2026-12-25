import numpy as np

# حدود العائقين: xmin, xmax, ymin, ymax بالمتر.
OBSTACLES = (
    (3.875, 4.125, -0.32, -0.08),
    (7.875, 8.125, 0.08, 0.32),
)

MIN_RANGE = 0.02
MAX_RANGE = 4.0
BEAM_ANGLES = np.linspace(-np.pi / 24, np.pi / 24, 9)


def _axis_interval(origin, direction, low, high):
    parallel = np.abs(direction) < 1e-12
    safe = np.where(parallel, 1.0, direction)

    a = (low - origin) / safe
    b = (high - origin) / safe
    inside = (low <= origin) & (origin <= high)

    near = np.where(
        parallel,
        np.where(inside, -np.inf, np.inf),
        np.minimum(a, b),
    )
    far = np.where(
        parallel,
        np.where(inside, np.inf, -np.inf),
        np.maximum(a, b),
    )
    return near, far


def expected_range(x, y, theta):
    """Expected range in metres; theta in radians; no echo returns inf."""
    x, y, theta = np.broadcast_arrays(
        np.asarray(x, dtype=float),
        np.asarray(y, dtype=float),
        np.asarray(theta, dtype=float),
    )

    if not all(np.isfinite(v).all() for v in (x, y, theta)):
        raise ValueError('Pose must be finite')

    c, s = np.cos(theta), np.sin(theta)

    # مكان الحساس بالنسبة لمركز base_link، بعد تدوير العربية.
    sensor_x = x + 0.2123*c - 0.0001*s
    sensor_y = y + 0.2123*s + 0.0001*c

    nearest = np.full(x.shape, np.inf)
    occupied = np.zeros(x.shape, dtype=bool)

    for xmin, xmax, ymin, ymax in OBSTACLES:
        occupied |= (
            (xmin <= sensor_x) & (sensor_x <= xmax)
            & (ymin <= sensor_y) & (sensor_y <= ymax)
        )

        for beam in BEAM_ANGLES:
            dx = np.cos(theta + beam)
            dy = np.sin(theta + beam)

            nx, fx = _axis_interval(sensor_x, dx, xmin, xmax)
            ny, fy = _axis_interval(sensor_y, dy, ymin, ymax)

            enter = np.maximum(nx, ny)
            leave = np.minimum(fx, fy)

            hit = (
                (enter <= leave)
                & (enter >= MIN_RANGE)
                & (enter <= MAX_RANGE)
            )

            nearest = np.minimum(
                nearest, np.where(hit, enter, np.inf)
            )

    # وجود الحساس داخل صندوق يعني مكانا غير صالح.
    return np.where(occupied, 0.0, nearest)