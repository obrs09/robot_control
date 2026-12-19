import math


def limited_step(current, desired, speeds, horizon):
    if horizon <= 0 or not math.isfinite(horizon):
        raise ValueError('Invalid trajectory horizon')
    if not all(math.isfinite(x) for x in [*current, *desired, *speeds]):
        raise ValueError('Nonfinite joint command')
    if any(speed <= 0 for speed in speeds):
        raise ValueError('Joint speed must be positive')
    return [float(start + max(-speed*horizon, min(speed*horizon, goal-start)))
            for start, goal, speed in zip(current, desired, speeds)]

