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
lock_dur = 0
lock_bg = 0.02
def control_loop(sensors):
    """Return (left_speed, right_speed) for the current sensor reading.

    `sensors` is a dict, e.g.:
        {'left_corner': 0.02, 'left': 0.41, 'middle': 0.95,
         'right': 0.05, 'right_corner': 0.01}

    ------------------------------------------------------------------
    TODO (participants): implement your PID line-following controller.
    ------------------------------------------------------------------
    A typical approach:
      1. Turn the 5 readings into ONE line-position error
      2. Feed that error through a PID controller:
      3. Drive the wheels differentially:
    """
    # ----- placeholder: drive straight slowly. REPLACE THIS. -----
    global integral
    global last_error
    global lost_count
    global lock_dur
    global lock_bg


    base_speed = 2.5
    kp = 0.95
    ki = 0.0
    kd = 0.2

    max_speed = 6.0          # clamp limit for final wheel speeds
    integral_limit = 50.0    # anti-windup clamp
    line_lost_threshold = 0.15
    search_after = 8         # frames before treating a gap as full line loss
    search_speed = 1.5
    p_lock = 5

    weights = {'left_corner': -2, 'left': -1, 'middle': 0,
         'right': 1, 'right_corner': 2}
    # print(sensors.values())
    # mean = sum(sensors.values())/5
    # print("Mean-",mean)
   

    ordered = sorted(sensors.values())
    background = ordered[len(ordered) // 2]
    if background<0.03:
        lock_dur+=1
        if lock_dur>p_lock:
            lock_bg=background




    # sensor_list = list(sensors.values())
    # background = sensor_list[-1] - Bad Idea
    # print("bg=", background)
    line_strength = {name: abs(value - background) for name, value in sensors.items()}
    # print(line_strength.values())

    total = sum(line_strength.values())

    if total > line_lost_threshold:
        # Normal case: at least one sensor sees the line
        weighted_sum = sum(weights[name] * s for name, s in line_strength.items())
        error = weighted_sum/total
        lost_count = 0
    else:
        # Edge case: no sensor differs from background at all - this is
        # either a dash gap or the robot has fully left the line.
        error = last_error
        lost_count += 1

    integral += error
    # Edge case: clamp integral so it can't wind up unboundedly while
    # the line is lost, or during a long sustained turn.
    integral = max(-integral_limit, min(integral_limit, integral))

    derivative = error - last_error
    correction = (kp * error) + (ki * integral) + (kd * derivative)
    last_error = error

    # Edge case: gap has lasted too long to be a normal dash - actively
    # search toward the last known direction instead of driving blind
    # on a stale error.
    if (sensors["left_corner"]+sensors["left"]+sensors["middle"])<0.09 and (sensors["right_corner"]+sensors["right"])>1.4:
        return -1.0,1.0
    if lost_count > search_after:
        direction = -1.0 if error >= 0 else 1.0
        left = search_speed * (1 + 0.6 * direction)
        right = search_speed * (1 - 0.6 * direction)
        return left, right

    left = base_speed + correction
    right = base_speed - correction

    # Edge case: clamp final speeds to a safe motor range.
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
