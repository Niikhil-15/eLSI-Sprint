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

CAL_SAMPLES = 100

def calibrate(client):
    """Run once at startup while sweeping the robot across the line."""
    mins = {}
    maxs = {}
    samples = {}

    for _ in range(CAL_SAMPLES):
        s = client.receive_sensor_data()
        for name, val in s.items():
            samples.setdefault(name, []).append(val)
            mins[name] = val if name not in mins else min(mins[name], val)
            maxs[name] = val if name not in maxs else max(maxs[name], val)

    # Polarity: over a full sweep the robot spends MORE time over background
    # than over the (narrow) line, so whichever side of the midpoint each
    # sensor sits on LESS often is the line side.
    line_is_high = {}
    for name in samples:
        lo, hi = mins[name], maxs[name]
        if hi - lo < 1e-6:
            line_is_high[name] = None      # dead/stuck sensor
            continue
        mid = (lo + hi) / 2
        frac_above_mid = sum(1 for v in samples[name] if v > mid) / len(samples[name])
        line_is_high[name] = frac_above_mid < 0.5

    return {'min': mins, 'max': maxs, 'line_is_high': line_is_high}

# The five line sensors, ordered left -> right across the robot.
# Each value is in [0.0, 1.0]; a higher value means the line is detected.
SENSOR_ORDER = ['left_corner', 'left', 'middle', 'right', 'right_corner']

integral = 0
last_error = 0
lost_count = 0
CAL = None

def normalize(value, name, cal):
    lo, hi = cal['min'][name], cal['max'][name]
    if cal['line_is_high'].get(name) is None:
        return 0.0                          # dead sensor: contributes nothing
    if hi - lo < 1e-6:
        return 0.0
    frac = (value - lo) / (hi - lo)
    frac = 0.0 if frac < 0.0 else (1.0 if frac > 1.0 else frac)
    return frac if cal['line_is_high'][name] else (1.0 - frac)


def control_loop(sensors):
    """Return (left_speed, right_speed) for the current sensor reading."""
    global integral
    global last_error
    global lost_count
    global CAL

    base_speed = 3.0
    kp = 0.85
    ki = 0.01
    kd = 0.6

    max_speed = 6.0
    integral_limit = 50.0
    line_lost_threshold = 0.05
    search_after = 8
    search_speed = 1.5

    weights = {'left_corner': -2, 'left': -1, 'middle': 0,
               'right': 1, 'right_corner': 2}

    line_strength = {name: normalize(value, name, CAL) for name, value in sensors.items()}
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
    global CAL 
    CAL = calibrate(client)
    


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
