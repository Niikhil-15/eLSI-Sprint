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

integral = 0
last_error = 0
lost_count = 0

def control_loop(sensors):
    global integral
    global last_error
    global lost_count

    # ---------------- PID Parameters ----------------
    kp = 1.0
    ki = 0.05
    kd = 0.9

    dt = 0.05                     # Simulation step (50 ms)

    max_speed = 6.0
    integral_limit = 20.0

    line_lost_threshold = 0.05
    search_after = 8
    search_speed = 1.0

    weights = {
        'left_corner': -2,
        'left': -1,
        'middle': 0,
        'right': 1,
        'right_corner': 2
    }

    # ---------------- Sensor Processing ----------------
    ordered = sorted(sensors.values())
    background = ordered[len(ordered) // 2]

    line_strength = {
        name: abs(value - background)
        for name, value in sensors.items()
    }

    total = sum(line_strength.values())

    # ---------------- Error Calculation ----------------
    if total > line_lost_threshold:

        weighted_sum = sum(
            weights[name] * line_strength[name]
            for name in SENSOR_ORDER
        )

        # Normalize error to approximately [-2, 2]
        error = weighted_sum / total

        lost_count = 0

        # Integrate only while line is visible
        integral += error * dt
        integral = max(-integral_limit,
                       min(integral_limit, integral))

    else:
        # Temporarily lost line
        error = last_error
        lost_count += 1

    # ---------------- PID ----------------
    derivative = (error - last_error) / dt

    correction = (
        kp * error +
        ki * integral +
        kd * derivative
    )

    # Limit correction
    # correction = max(-4.5, min(4.5, correction))

    last_error = error

    # ---------------- Search Mode ----------------
    if lost_count > search_after:

        direction = 1 if last_error >= 0 else -1

        left = search_speed * (1 + 0.5 * direction)
        right = search_speed * (1 - 0.5 * direction)

        return left, right

    # ---------------- Dynamic Speed ----------------
    # Fast on straights, slow on turns
    base_speed = 2.0 - 0.5 * abs(error)
    base_speed = max(1.8, min(2.0, base_speed))

    left = base_speed + correction
    right = base_speed - correction

    # Clamp motor speeds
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
