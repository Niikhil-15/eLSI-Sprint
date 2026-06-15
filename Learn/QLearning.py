import numpy as np
import random

# Grid dimensions
GRID_SIZE = 4

# Actions
ACTIONS = [ 'up', 'down', 'left', 'right' ] 
ACTION_COUNT = len(ACTIONS)

# Rewards
GOAL_STATE = (3, 3)
OBSTACLES = [(1, 1), (2, 2)]

def is_valid_state(state):
    """Check if the state is inside the grid and not an obstacle."""
    r, c = state
    if r < 0 or r >= GRID_SIZE or c < 0 or c >= GRID_SIZE:
        return False
    if state in OBSTACLES:
        return False
    return True


def get_next_state(state, action):
    """Return the next state given the current state and action."""
    r, c = state
    if action == 'up':
        r -= 1
    elif action == 'down':
        r += 1
    elif action == 'left':
        c -= 1
    elif action == 'right':
        c += 1

    new_state = (r, c)
    if not is_valid_state(new_state):
        return state  # Stay in same place if move invalid
    return new_state


def get_reward(state):
    """Reward function based on the agent’s current state."""
    if state == GOAL_STATE:
        return 10
    elif state in OBSTACLES:
        return -10
    else:
        return -1


def is_valid_state(state):
    """Check if the state is inside the grid and not an obstacle."""
    r, c = state
    if r < 0 or r >= GRID_SIZE or c < 0 or c >= GRID_SIZE:
        return False
    if state in OBSTACLES:
        return False
    return True


def get_next_state(state, action):
    """Return the next state given the current state and action."""
    r, c = state
    if action == 'up':
        r -= 1
    elif action == 'down':
        r += 1
    elif action == 'left':
        c -= 1
    elif action == 'right':
        c += 1

    new_state = (r, c)
    if not is_valid_state(new_state):
        return state  # Stay in same place if move invalid
    return new_state


def get_reward(state):
    """Reward function based on the agent’s current state."""
    if state == GOAL_STATE:
        return 10
    elif state in OBSTACLES:
        return -10
    else:
        return -1
    
Q = {}
for row in range(GRID_SIZE):
    for col in range(GRID_SIZE):
        Q[(row, col)] = {a: 0 for a in ACTIONS}

    
# Hyperparameters
alpha = 0.8     # Learning rate
gamma = 0.95    # Discount factor
epsilon = 0.2   # Exploration rate
episodes = 500  # Number of training episodes

for ep in range(episodes):
    state = (0, 0)  # Start state
    done = False

    while not done:
        # 1. Choose action (ε-greedy policy)
        if random.uniform(0, 1) < epsilon:
            action = random.choice(ACTIONS)   # Explore
        else:
            action = max(Q[state], key=Q[state].get)  # Exploit

        # 2. Take action and observe outcome
        next_state = get_next_state(state, action)
        reward = get_reward(next_state)

        # 3. Apply Q-learning formula
        old_value = Q[state][action]
        next_max = max(Q[next_state].values())

        new_value = old_value + alpha * (reward + gamma * next_max - old_value)
        Q[state][action] = new_value

        # 4. Move to next state
        state = next_state

        # 5. End if goal reached
        if state == GOAL_STATE:
            done = True

state = (0, 0)
path = [state]

while state != GOAL_STATE:
    action = max(Q[state], key=Q[state].get)
    state = get_next_state(state, action)
    path.append(state)

print("Learned Path to Goal:")
print(path)

