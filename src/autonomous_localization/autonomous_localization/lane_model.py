import numpy as np

WIDTH, HEIGHT = 640, 480
FX = FY = WIDTH / (2.0 * np.tan(0.9337511498169663 / 2.0))
CX, CY = WIDTH / 2.0, HEIGHT / 2.0
SCAN_ROW = 396

CAMERA_X = 0.1451503662
CAMERA_Y = 0.00004981513819
CAMERA_Z = 0.03250000182 + 0.1682139286
CAMERA_PITCH = -0.08854607145

TAPE_Z = 0.002
BOUNDARY_Y = np.array([0.4, 0.0, -0.4])


def expected_lane_centres(x, y, theta, base_pitch=-0.00420084, *, finite_extent=True):
    """Task 2 projection: position in metres, angles in radians.

    Returns left/right lane-centre pixels at row 396.
    Returns nan when all three boundaries cannot be seen.
    Assumes negligible body roll.
    finite_extent=False models only centre pixels of the observed parallel lines.
    It deliberately supplies no longitudinal endpoint/visibility measurement.
    """
    x, y, theta = np.broadcast_arrays(
        np.asarray(x, dtype=float),
        np.asarray(y, dtype=float),
        np.asarray(theta, dtype=float),
    )

    if (not all(np.isfinite(v).all() for v in (x, y, theta))
            or not np.isfinite(base_pitch)):
        raise ValueError('Pose and resting pitch must be finite')

    cb, sb = np.cos(base_pitch), np.sin(base_pitch)
    forward_offset = cb*CAMERA_X + sb*CAMERA_Z
    camera_height = -sb*CAMERA_X + cb*CAMERA_Z

    c, s = np.cos(theta), np.sin(theta)
    camera_x = x + c*forward_offset - s*CAMERA_Y
    camera_y = y + s*forward_offset + c*CAMERA_Y

    pitch = base_pitch + CAMERA_PITCH
    row_ray = (SCAN_ROW - CY) / FY
    ahead = np.cos(pitch) - row_ray*np.sin(pitch)
    vertical = -np.sin(pitch) - row_ray*np.cos(pitch)

    if vertical >= -1e-9 or camera_height <= TAPE_Z:
        return np.full(x.shape, np.nan), np.full(x.shape, np.nan)

    depth = (TAPE_Z - camera_height) / vertical
    safe_c = np.where(c > 1e-6, c, 1.0)

    horizontal_ray = (
        camera_y[..., None]
        + depth*ahead*s[..., None]
        - BOUNDARY_Y
    ) / (depth*safe_c[..., None])

    pixels = CX + FX*horizontal_ray

    ground_x = camera_x[..., None] + depth*(
        ahead*c[..., None] + horizontal_ray*s[..., None]
    )

    visible = (
        (c > 1e-6)
        & np.all((pixels >= 0.0) & (pixels <= WIDTH - 1), axis=-1)
        & (np.all((ground_x >= 0.0) & (ground_x <= 10.0), axis=-1)
           if finite_extent else True)
    )

    left = (pixels[..., 0] + pixels[..., 1]) / 2.0
    right = (pixels[..., 1] + pixels[..., 2]) / 2.0

    return (
        np.where(visible, left, np.nan),
        np.where(visible, right, np.nan),
    )
