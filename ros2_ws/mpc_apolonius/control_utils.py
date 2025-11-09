
import numpy as np
from cooperative_pursuer import compute_local_polar
from module_kinematics import ssa



def velocity_to_controls(velocity, pursuer_state, evader_state):
    print("\ncooperative velocity:", velocity)
    vx, vy = velocity

    # Get positions
    pursuer_pos = pursuer_state[6:8]
    evader_pos = evader_state[6:8]

    # Relative position
    dx = evader_pos[0] - pursuer_pos[0]
    dy = evader_pos[1] - pursuer_pos[1]

    # Angle to evader
    _, alpha = compute_local_polar(pursuer_pos, evader_pos)

    print("\nVelocity Command Analysis:")
    print(f"Raw velocity command: vx={vx:.2f}, vy={vy:.2f}")

    # Hunting and surrounding directions
    hunting_direction = np.array([-np.cos(alpha), -np.sin(alpha)])
    surrounding_direction = np.array([np.sin(alpha), np.cos(alpha)])

    # Velocity components
    v_hunting = np.dot([vx, vy], hunting_direction)
    v_surrounding = np.dot([vx, vy], surrounding_direction)

    print(f"Velocity components:")
    print(f"- Hunting velocity: {v_hunting:.2f}")
    print(f"- Surrounding velocity: {v_surrounding:.2f}")

    # Desired heading
    desired_heading = np.arctan2(vy, vx)
    current_heading = pursuer_state[11]

    # Heading error (wrapped)
    heading_error = ssa(desired_heading - current_heading)

    print("\nHeading Analysis:")
    print(f"Alpha (to evader): {np.degrees(alpha):.1f}°")
    print(f"Current heading: {np.degrees(current_heading):.1f}°")
    print(f"Desired heading: {np.degrees(desired_heading):.1f}°")
    print(f"Heading error: {np.degrees(heading_error):.1f}°")

    # Calculate speed command based on dominant behavior
    speed = np.sqrt(vx**2 + vy**2)

    # PID control parameters
    Kp = 0.7
    
    Kd = 0.5
   
   
   
    

    # PID control
    yaw_rate = pursuer_state[5]
    raw_rudder_command = Kp * heading_error + Kd * (-yaw_rate) 
    max_rudder = 35 
    
    limit_rudder=np.clip(raw_rudder_command, -max_rudder,max_rudder)

    rudder_command=limit_rudder 
    print("\nControl Output:") 
    print(f"Speed command: {speed:.2f} m/s")
    # print(f"RPM command: {rpm:.1f}")
    print(f"Rudder angle at controls utils in deg: {rudder_command:.1f}°")
    nominal_speed = 0.5
    base_rpm = 5.0
    rpm = base_rpm * (speed / nominal_speed)
    rpm = np.clip(rpm, 1.0, 5.0)
    

    return rpm, rudder_command
# ...existing code...
# def velocity_to_controls(velocity, pursuer_state, evader_state):
#     """
#     Convert cooperative velocity -> (rpm, rudder_rad) with smoothing and rate limiting.
#     Expects pursuer_state[11] = heading (rad). Uses pursuer_state[12] as previous rudder (rad)
#     if available; otherwise prev = 0.0.
#     """
#     vx, vy = velocity

#     # Positions (not used directly here but kept for debug/extension)
#     pursuer_pos = np.asarray(pursuer_state[6:8], dtype=float)
#     evader_pos = np.asarray(evader_state[6:8], dtype=float)

#     # Angle to evader (radians)
#     _, alpha = compute_local_polar(pursuer_pos, evader_pos)

#     # Desired heading from cooperative velocity (handle zero velocity)
#     if abs(vx) < 1e-6 and abs(vy) < 1e-6:
#         desired_heading = float(pursuer_state[11])  # no change
#     else:
#         desired_heading = np.arctan2(vy, vx)

#     current_heading = float(pursuer_state[11])
#     # ssa should wrap into [-pi, pi]
#     heading_error = ssa(desired_heading - current_heading)

#     # Simple debug prints (keep or remove)
#     print(f"[CTRL] pos={pursuer_pos}, alpha_deg={np.degrees(alpha):.1f}, "
#           f"cur_deg={np.degrees(current_heading):.1f}, des_deg={np.degrees(desired_heading):.1f}, "
#           f"err_deg={np.degrees(heading_error):.1f}")

#     # Speed command
#     speed = float(np.hypot(vx, vy))

#     # Tuned PID-ish gains (reduce aggressiveness)
#     Kp = 1.8
#     Kd = 0.5

#     # derivative input (yaw rate)
#     yaw_rate = float(pursuer_state[5])

#     # raw command (radians)
#     raw_rudder_command = Kp * heading_error + Kd * (-yaw_rate)

#     # deadband to avoid small jitter (radians)
#     deadband_deg = 1.0
#     if abs(heading_error) < np.radians(deadband_deg):
#         raw_rudder_command = 0.0

#     # previous rudder (store in state[12] if available)
#     try:
#         prev_rudder = float(pursuer_state[12])
#     except Exception:
#         prev_rudder = 0.0

#     # low-pass filter toward raw command
#     dt = 0.1                 # control loop dt (adjust to your loop)
#     tau = 0.1               # time constant (increase to smooth more)
#     alpha = dt / (tau + dt)
#     smoothed = (1.0 - alpha) * prev_rudder + alpha * raw_rudder_command

#     # rate limiting (deg/s -> rad/s)
#     max_rate_deg_s = 10.0
#     max_delta = np.radians(max_rate_deg_s) * dt
#     delta = np.clip(smoothed - prev_rudder, -max_delta, max_delta)
#     rudder_command = prev_rudder + delta

#     # final clip (radians)
#     max_rudder = np.radians(35.0)
#     rudder_command = float(np.clip(rudder_command, -max_rudder, max_rudder))
    
#     # update stored previous rudder (useful if pursuer_state is local copy)
#     try:
#         pursuer_state[12] = rudder_command
#     except Exception:
#         pass
#     command_rudder_deg = np.degrees(rudder_command) 
#     # rpm mapping (unchanged)
#     nominal_speed = 0.5
#     base_rpm = 5.0
#     rpm = base_rpm * (speed / nominal_speed)
#     rpm = float(np.clip(rpm, 1.0, 5.0))

#     print(f"[CTRL] raw_deg={np.degrees(raw_rudder_command):.2f}, "
#           f"smoothed_deg={np.degrees(rudder_command):.2f}, rpm={rpm:.2f}")

#     return rpm, command_rudder_deg
# # ...existing code...