"""
===================================================
    eLSI Sprint 1 - Task 1A : PID Line Following
===================================================

Participant template.

HOW TO RUN
  1. Open the Task 1A scene in CoppeliaSim.
  2. Start the bridge:   python3 bridge_task1a.py --eval
  3. Run this file:      python3 task1a_template.py

WHAT YOU IMPLEMENT
  Only control_loop(). Everything else (connecting, receiving sensors,
  sending motor commands) is handled for you by CoppeliaClient.
  Don't Edit this file except control_loop().
  You can add helper functions if you like.

Team ID: [ XXX ]
"""

import time

from connector_task1a import CoppeliaClient

# The five line sensors, ordered left -> right across the robot.
# Each value is in [0.0, 1.0]; a higher value means the line is detected.
SENSOR_ORDER = ['left_corner', 'left', 'middle', 'right', 'right_corner']

running_min = {}
running_max = {}
integral = 0.0
last_error = 0.0
lost_count = 0
line_is_high = None      # current committed polarity
pending_vote = None      # candidate polarity being tested
pending_streak = 0       # how many consecutive frames pending_vote has held


def control_loop(sensors):
    global integral, last_error, lost_count
    global running_min, running_max
    global line_is_high, pending_vote, pending_streak

    base_speed = 3.0
    kp = 1.2
    ki = 0.01
    kd = 0.31

    max_speed = 6.0
    integral_limit = 50.0
    line_lost_threshold = 0.05
    search_after = 8
    search_speed = 1.5
    flip_confirm_frames = 6   # frames a new polarity must hold before we commit
                               # (must be longer than any corner's full-coverage blip,
                               # shorter than time spent crossing onto new surface)

    weights = {'left_corner': -2, 'left': -1, 'middle': 0,
               'right': 1, 'right_corner': 2}

    # --- running min/max per sensor, for normalization only ---
    for name, val in sensors.items():
        if name not in running_min:
            running_min[name] = val
            running_max[name] = val
        else:
            if val < running_min[name]:
                running_min[name] = val
            if val > running_max[name]:
                running_max[name] = val

    raw_frac = {}
    for name, val in sensors.items():
        lo, hi = running_min[name], running_max[name]
        if hi - lo < 1e-6:
            raw_frac[name] = 0.5
        else:
            f = (val - lo) / (hi - lo)
            raw_frac[name] = 0.0 if f < 0.0 else (1.0 if f > 1.0 else f)

    # --- per-frame candidate vote (minority side = line) ---
    high_count = sum(1 for f in raw_frac.values() if f > 0.5)
    vote = high_count < (len(raw_frac) / 2)

    if line_is_high is None:
        # very first frame: no committed polarity yet, trust the vote directly
        line_is_high = vote
        pending_vote = vote
        pending_streak = 0
    elif vote == line_is_high:
        # agrees with what we already believe -> nothing pending
        pending_vote = None
        pending_streak = 0
    else:
        # disagrees with committed polarity -> track how long this persists
        if vote == pending_vote:
            pending_streak += 1
        else:
            pending_vote = vote
            pending_streak = 1

        if pending_streak >= flip_confirm_frames:
            # sustained disagreement (real crossover, not a corner blip) -> commit
            line_is_high = vote
            pending_vote = None
            pending_streak = 0

    line_strength = {
        name: (f if line_is_high else (1.0 - f))
        for name, f in raw_frac.items()
    }

    total = sum(line_strength.values())

    if total > line_lost_threshold:
        weighted_sum = sum(weights[name] * s for name, s in line_strength.items())
        error = weighted_sum / total
        lost_count = 0
    else:
        error = last_error
        lost_count += 1

    integral += error
    integral = max(-integral_limit, min(integral_limit, integral))

    derivative = error - last_error
    correction = (kp * error) + (ki * integral) + (kd * derivative)
    last_error = error

    if lost_count > search_after:
        direction = 1.0 if error >= 0 else -1.0
        left = search_speed * (1 + 0.6 * direction)
        right = search_speed * (1 - 0.6 * direction)
        return left, right

    left = base_speed + correction
    right = base_speed - correction

    left = max(-max_speed, min(max_speed, left))
    right = max(-max_speed, min(max_speed, right))

    return left, right
def main():
    client = CoppeliaClient(host="127.0.0.1", port=50002)
    client.connect()
    print("Connected to bridge_task1a. Running... (Ctrl+C to stop)")

    last_sensors = None
    try:
        while True:
            # Pull the freshest sensor packet; reuse the last one between packets.
            sensors = client.receive_sensor_data()
            if sensors is not None:
                last_sensors = sensors
            if last_sensors is None:
                time.sleep(0.02)
                continue

            left, right = control_loop (last_sensors)
            client.send_motor_command(left, right)

            time.sleep(0.05)   # ~20 Hz control loop
    except KeyboardInterrupt:
        print("\nStopping...")
    finally:
        try:
            client.send_motor_command(0.0, 0.0)   # stop the robot
        except Exception:
            pass
        client.close()


if __name__ == "__main__":
    main()
