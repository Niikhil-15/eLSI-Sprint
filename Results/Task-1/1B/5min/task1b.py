"""
===================================================
    eLSI Sprint 1 - Task 1B : Q-Learning
===================================================

Participant template.

HOW TO RUN
  1. Open the Task 1B scene in CoppeliaSim.
  2. Start the bridge:   python3 bridge_task1b.py --eval
  3. Train:              python3 task1b_template.py --mode train
     Test (no learning): python3 task1b_template.py --mode test

MODES
  train : choose actions with exploration AND update the Q-table.
          The Q-table is saved to disk on exit.
  test  : load the saved Q-table, act greedily, and DO NOT update it.

WHAT YOU IMPLEMENT
  get_state()     - how to turn the 5 sensor values into a discrete state.
  get_reward()    - how good the latest reading is.
  choose_action() - which action to take in a given state (the policy).

Team ID: [ 499 ]
"""

import time
import os
import pickle
import random
import argparse
import statistics

from connector_task1b import CoppeliaClient

# The five line sensors, ordered left -> right across the robot ([0.0, 1.0]).
SENSOR_ORDER = ['left_corner', 'left', 'middle', 'right', 'right_corner']

# Weights used to turn 5 sensor readings into a single position estimate.
# left_corner=-2 ... middle=0 ... right_corner=+2  (matches Task 1A PID)
POSITION_WEIGHTS = [-2.0, -1.0, 0.0, 1.0, 2.0]

# Action set: index -> (left_speed, right_speed).
# Speeds are back-calculated from the working Task 1A PID at each error level:
#   base_speed=4.0, kp=1.3, max_speed=6.0 → correction = kp * error
#   left = base + correction,  right = base - correction  (clamped to ±6)
#
#   Action  error   left   right   description
#   ------  -----   ----   -----   -----------
#     0     -2.0    1.40   6.00    hard left  (line far right)
#     1     -1.0    2.70   5.30    soft left
#     2      0.0    4.00   4.00    straight   (line centered)
#     3     +1.0    5.30   2.70    soft right
#     4     +2.0    6.00   1.40    hard right (line far left)
#
# LOST recovery actions (from Task 1A search_speed=1.5):
#     5             -1.5   +1.5    spin right (last error was negative)
#     6             +1.5   -1.5    spin left  (last error was positive)
ACTIONS = [
    (1.40, 4.00),   # 0: hard left
    (2.30, 3.40),   # 1: soft left
    (3.00, 3.00),   # 2: straight
    (3.40, 2.30),   # 3: soft right
    (4.00, 1.40),   # 4: hard right
    (-1.5,  1.5),   # 5: spin right (lost, last saw line to the right)
    ( 1.5, -1.5),   # 6: spin left  (lost, last saw line to the left)
]

# Hyper parameters (match Task 1A: fast, decisive corrections)
ALPHA   = 0.1    # learning rate
GAMMA   = 0.9    # discount factor
EPSILON = 0.15   # exploration rate in train mode (small: PID already tells us good actions)

# Below this total median-relative contrast the line is considered lost.
LINE_PRESENCE_THRESHOLD = 0.15

# Saved next to this script.
Q_TABLE_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "q_table.pkl")


# =============================================================================
#  Helper  (same median-based approach as Task 1A, polarity-agnostic)
# =============================================================================
def _line_position(sensors):
    """Return (position, total_contrast).

    Uses the MEDIAN of the 5 readings as the background estimate so that a
    single bright/dark outlier (the line sensor) doesn't skew the baseline —
    identical to what the Task 1A PID does with `ordered[len//2]`.

    position : weighted centre of mass of per-sensor contrast, in [-2, 2].
    total    : sum of contrasts; low → line not visible.
    """
    values = [sensors[name] for name in SENSOR_ORDER]
    background = statistics.median(values)            # robust to 1-2 outliers
    activations = [abs(v - background) for v in values]
    total = sum(activations)
    if total <= LINE_PRESENCE_THRESHOLD:
        return 0.0, total
    weighted_sum = sum(a * w for a, w in zip(activations, POSITION_WEIGHTS))
    return weighted_sum / total, total


# =============================================================================
#  Participants: get_state, get_reward, choose_action
# =============================================================================
def get_state(sensors):
    """Discretise the continuous line position into a small set of states.

    States:
      "LOST_R" : line lost, last known position was right  (→ spin right)
      "LOST_L" : line lost, last known position was left   (→ spin left)
      "LOST"   : line lost, no history yet                 (→ spin right default)
      -4       : line far right  (position ≈ -2.0)
      -2       : line right      (position ≈ -1.0)
       0       : line centered
      +2       : line left
      +4       : line far left   (position ≈ +2.0)
      (odd values possible for in-between readings)
    """
    position, total = _line_position(sensors)
    if total <= LINE_PRESENCE_THRESHOLD:
        # Carry the last known direction into the state name so choose_action
        # can pick the correct spin direction without extra globals.
        if _line_position.last_pos < 0:
            return "LOST_R"
        elif _line_position.last_pos > 0:
            return "LOST_L"
        else:
            return "LOST"

    _line_position.last_pos = position
    position = max(-2.0, min(2.0, position))
    return int(round(position * 2))   # 9 buckets: -4,-3,-2,-1,0,+1,+2,+3,+4

_line_position.last_pos = 0.0        # simple function attribute as persistent state


def get_reward(sensors, state):
    """Reward function ported from Task 1A logic.

    +1.0  when perfectly centred  (position == 0)
     0.0  when at edge of sensor array (position == ±2)
    -10.0 when line is lost entirely
    """
    if isinstance(state, str):   # any "LOST*" state
        return -10.0

    position, _ = _line_position(sensors)
    reward = 1.0 - (position ** 2) / 4
    if state == 0:          # perfectly centred bucket
        reward += 0.5       # extra incentive to stay here
    return reward


def choose_action(agent, state, training):
    """Epsilon-greedy policy with hard-coded LOST recovery.

    When the line is lost we bypass Q-table lookup and immediately return
    the correct spin action (matching Task 1A's search behaviour), so the
    agent never has to learn recovery from scratch — it already works on
    step 1 of training.
    """
    # --- LOST recovery: mirror Task 1A exactly, no exploration needed ---
    if state == "LOST_R":
        return 5   # spin right
    if state == "LOST_L":
        return 6   # spin left
    if state == "LOST":
        return 5   # default spin right

    # --- Normal line-following: epsilon-greedy ---
    agent._ensure(state)
    if training and random.random() < agent.epsilon:
        return random.randrange(5)   # only explore driving actions (0-4), not spins

    q_values = agent.q_table[state][:5]   # ignore spin slots for on-line states
    best_q = max(q_values)
    best_actions = [a for a, q in enumerate(q_values) if q == best_q]
    return random.choice(best_actions)


# =============================================================================
#  Q-learning agent (Don't Edit this)
# =============================================================================
class QLearningAgent:
    def __init__(self, n_actions, alpha, gamma, epsilon, path):
        self.n_actions = n_actions
        self.alpha = alpha
        self.gamma = gamma
        self.epsilon = epsilon
        self.path = path
        self.q_table = {}

    def _ensure(self, state):
        if state not in self.q_table:
            self.q_table[state] = [0.0] * self.n_actions

    def update(self, state, action, reward, next_state):
        """Q-learning update. Called only in train mode."""
        self._ensure(state)
        self._ensure(next_state)
        best_next = max(self.q_table[next_state])
        td_target = reward + self.gamma * best_next
        self.q_table[state][action] += self.alpha * (td_target - self.q_table[state][action])

    def load(self):
        if os.path.exists(self.path):
            with open(self.path, "rb") as f:
                self.q_table = pickle.load(f)
            print(f"Loaded Q-table ({len(self.q_table)} states) from {self.path}")
            return True
        return False

    def save(self):
        with open(self.path, "wb") as f:
            pickle.dump(self.q_table, f)
        print(f"Saved Q-table ({len(self.q_table)} states) to {self.path}")


# =============================================================================
#  Main loop
# =============================================================================
def run(mode):
    training = (mode == "train")

    agent = QLearningAgent(len(ACTIONS), ALPHA, GAMMA, EPSILON, Q_TABLE_PATH)
    loaded = agent.load()
    if not training and not loaded:
        print("ERROR: test mode needs a trained Q-table. Run --mode train first.")
        return

    client = CoppeliaClient(host="127.0.0.1", port=50002)
    client.connect()
    print(f"Connected to bridge_task1b. Mode = {mode}. (Ctrl+C to stop)")

    last_sensors = None
    prev_state = None
    prev_action = None
    reward = 0.0

    try:
        while True:
            sensors = client.receive_sensor_data()
            if sensors is not None:
                last_sensors = sensors
            if last_sensors is None:
                time.sleep(0.02)
                continue

            state = get_state(last_sensors)
            reward = get_reward(last_sensors, state)
            if training and prev_state is not None:
                agent.update(prev_state, prev_action, reward, state)

            action = choose_action(agent, state, training)
            left, right = ACTIONS[action]
            client.send_motor_command(
                left, right,
                state=state,
                reward=reward,
                action=action,
            )

            prev_state, prev_action = state, action
            time.sleep(0.05)   # ~20 Hz
    except KeyboardInterrupt:
        print("\nStopping...")
    finally:
        try:
            client.send_motor_command(0.0, 0.0, state=0, reward=0.0, action=0)
        except Exception:
            pass
        client.close()
        if training:
            agent.save()


def main():
    parser = argparse.ArgumentParser(description="Task 1B - Q-Learning")
    parser.add_argument("--mode", choices=["train", "test"], default="train",
                        help="train: explore + update Q-table; test: greedy, no update")
    args = parser.parse_args()
    run(args.mode)


if __name__ == "__main__":
    main()