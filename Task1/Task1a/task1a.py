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
base_speed = 4.0
kp = 1.3
ki = 0.0
kd = 0.87

max_speed = 6.0          # clamp limit for final wheel speeds
integral_limit = 50.0    # anti-windup clamp
line_lost_threshold = 0.15
search_after = 4         # frames before treating a gap as full line loss
search_speed = 1.5
weights = {'left_corner': -2, 'left': -1, 'middle': 0,
         'right': 1, 'right_corner': 2}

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

    global lost_count


    global max_speed         # clamp limit for final wheel speeds
    global integral_limit    # anti-windup clamp
    global line_lost_threshold 
    global search_after       # frames before treating a gap as full line loss
    global search_speed 
    global weights

    ordered = sorted(sensors.values())
    background = ordered[len(ordered) // 2]
    line_strength = {name: abs(value - background) for name, value in sensors.items()}

    def pid_control(line_strength):
        global kp 
        global ki
        global kd 
        global integral
        global last_error
        global base_speed

        total = sum(line_strength.values())
        weighted_sum = sum(weights[name] * s for name, s in line_strength.items())
        error = weighted_sum/total
        derivative = error - last_error
        correction = (kp * error) + (ki * integral) + (kd * derivative)
        last_error = error
        left = base_speed + correction
        right = base_speed - correction
        return left, right
    
    # print("lost_count-",lost_count)


    if sum(line_strength.values())>line_lost_threshold:
        lost_count = 0
        left,right=pid_control(line_strength)
        # print(f"Left {left} Right {right}")
        # time.sleep(0.001)
        return left,right
    else :
        if last_error < 0:
            return -search_speed, search_speed   # rotate right
        elif last_error > 0:
            return search_speed, -search_speed   # rotate left
        else:
            return -search_speed, search_speed   # default direction
        # lost_count+=1

        # if lost_count <= search_after:
            # Grace period: line probably still nearby (gap, dash, noise).
            # Keep coasting gently in the last known direction instead of
            # immediately spinning — cheaper to recover from if line reappears.
        #     if last_error < 0:
        #         return base_speed * 0.5, base_speed * 0.5 - abs(last_error) * 2
        #     elif last_error > 0:
        #         return base_speed * 0.5 + abs(last_error) * 2, base_speed * 0.5
        #     else:
        #         return base_speed * 0.5, base_speed * 0.5

        # else:
            # Grace period expired — commit to a full rotational search
        #     if last_error < 0:
        #         return -search_speed, search_speed   # rotate right
        #     elif last_error > 0:
        #         return search_speed, -search_speed   # rotate left
        #     else:
        #         return search_speed, -search_speed   # default direction
        # else :
        #     left,right = pid_control(line_strength)
        #     return left,right

        

    # else: 
    #     if last_error < 0:
    #         # // line was drifting left, so it went missing while turning left
    #         lost_count-=1
    #         return -search_speed,search_speed
    #     elif last_error > 0:
    #         # // line was drifting right, so it went missing while turning right
    #         lost_count-=1
    #         return search_speed,-search_speed
    #     else:
    #         # // no history yet, default search direction
    #         return -search_speed,search_speed

    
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
