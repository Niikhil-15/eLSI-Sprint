import numpy as np
import matplotlib.pyplot as plt

# Simulation
dt = 0.1            # Timestep (seconds)
total_time = 20.0   # Total simulation time
steps = int(total_time / dt)

# System
setpoint = 10.0     # Target position
x = 0.0             # Initial position

# PID gains (tune these!)
Kp = 2.0
Ki = 0.0
Kd = 0.5


class PID:
    def __init__(self, Kp, Ki, Kd):
        self.Kp = Kp
        self.Ki = Ki
        self.Kd = Kd
        self.prev_error = 0.0
        self.integral = 0.0

    def compute(self, setpoint, measured, dt):
        error = setpoint - measured

        # Proportional term
        P = self.Kp * error

        # Integral term (accumulates past error)
        self.integral += error * dt
        I = self.Ki * self.integral

        # Derivative term (rate of change of error)
        derivative = (error - self.prev_error) / dt
        D = self.Kd * derivative

        self.prev_error = error
        return P + I + D


pid = PID(Kp, Ki, Kd)

positions = []
time_log = []

for step in range(steps):
    # 1. Compute control signal
    u = pid.compute(setpoint, x, dt)

    # 2. Apply control to the cart (very simple model)
    x = x + u * dt

    # 3. Log data for plotting
    positions.append(x)
    time_log.append(step * dt)

# print(positions, time_log)
plt.plot(time_log, positions, label="Cart position")
plt.axhline(setpoint, color='r', linestyle='--', label="Setpoint")
plt.xlabel("Time (s)")
plt.ylabel("Position")
plt.title(f"PID Response (Kp={Kp}, Ki={Ki}, Kd={Kd})")
plt.legend()
plt.grid(True)
plt.show()
