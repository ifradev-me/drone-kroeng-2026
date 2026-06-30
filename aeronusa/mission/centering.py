"""
Shared centering control used by the bottom-camera missions (align_marker,
payload_drop, precision_land).

The bottom camera faces down; a normalized centering error (ex, ey) maps to a
body velocity that drives the target back to image center:
    target RIGHT of center (ex > 0)      -> move RIGHT   (+vy)
    target toward TOP of image (ey < 0)  -> move FORWARD (+vx)
(assuming image-top points toward the drone's nose; flip via the *_sign args).
"""


def velocity_from_error(ex, ey, lat_pid, fwd_pid, dt, lat_sign=1.0,
                        fwd_sign=1.0):
    """Map a normalized centering error to a body velocity (vx, vy).

    Pure function (no I/O) so the sign convention is unit-testable without a
    camera or a vehicle.
    """
    vy = lat_sign * lat_pid.update(ex, dt)
    vx = fwd_sign * fwd_pid.update(-ey, dt)
    return vx, vy
