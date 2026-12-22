"""How a controller or planner takes over new speeds while the car drives. No ROS."""
import json

import numpy as np

TOPIC, RESET_TOPIC = '/speed_fit/profiles', '/speed_fit/reset'
CHANGE_ACCEL = 1.0      # [m/s^2] of the grip that a change of the profile itself may cost


def encode(sha256, estimate, limits, speeds):
    """`estimate` is what the car can do, `limits` what the speeds were calculated with."""
    return json.dumps({'raceline_sha256': sha256, 'estimate': {k: round(v, 3) for k, v in estimate.items()},
                       'limits': {k: round(v, 3) for k, v in limits.items()},
                       'speeds': [[round(float(x), 3) for x in v] for v in speeds]})


def blend(old, new, ahead):
    """The old speeds at the car, the new ones as soon as CHANGE_ACCEL allows. `ahead` [m] of every point."""
    room = 2.0 * CHANGE_ACCEL * np.asarray(ahead)
    old, new = np.asarray(old) ** 2, np.asarray(new) ** 2
    return np.sqrt(np.clip(new, np.maximum(old - room, 0.0), old + room))
