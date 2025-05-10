
# import rclpy
# from rclpy.node import Node
# from sensor_msgs.msg import Imu
# from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
# from std_msgs.msg import Float64
# import numpy as np
# import scipy.linalg
# from scipy.integrate import solve_ivp

# # adjust your python path as needed\import sys
# import sys
# sys.path.append('/workspaces/mavlab/') 

# from ros2_ws.src.student.tut_03.read_input import read_input
# from ros2_ws.src.student.tut_03.class_vessel import Vessel
# from ros2_ws.src.student.tut_03.simulate import simulate
# from ros2_ws.src.student.tut_03.module_kinematics import eul_to_quat, eul_to_rotm, quat_to_eul, rotm_to_eul,ssa, clip,quat_to_rotm

# class EKF:
#     def __init__(self, sampling_rate, n_states=13, n_inp=1, logger=None):
#         self.dt = 1.0 / sampling_rate
#         self.n_states = n_states
#         self.n_inp = n_inp
#         self.x = np.zeros((n_states, 1))
#         self.P = np.eye(n_states) * .01
#         self.E = np.eye(n_states)
#         eps = 1e-7
#         self.Q = eps * np.eye(n_states)

#         self.Q[0:3, 0:3] *= .1  # More uncertainty in velocity states
#         self.Q[6:9, 6:9] *= 10.0   # More uncertainty in position states
#         self.Q[1,1] *= 0.001      # Less trust in sway
        
#         self.logger = logger
        
#     def jacobian(self, fun, x0):
#         x0 = x0.flatten()
#         f0 = fun(x0)
#         m, n = f0.size, x0.size
#         J = np.zeros((m, n))
#         eps = 1e-6
#         for i in range(n):
#             dx = np.zeros(n)
#             dx[i] = eps
#             f1 = fun(x0 + dx)
#             f2 = fun(x0 - dx)
#             J[:, i] = (f1 - f2) / (2 * eps)
#         return J

#     def predict(self, u, plant_model):
#         x0 = self.x.flatten()
#         dt = self.dt
#         f = lambda t, x: plant_model(t, x, u)
#         k1 = plant_model(0, x0)
#         k2 = plant_model(dt/2, x0 + dt/2 * k1)
#         k3 = plant_model(dt/2, x0 + dt/2 * k2)
#         k4 = plant_model(dt, x0 + dt * k3)
#         x_pred = x0 + dt/6 * (k1 + 2*k2 + 2*k3 + k4)
#         F = self.jacobian(lambda x: f(0, x), x_pred)

#         try:
#             P_pred = F @ self.P @ F.T + self.E @ self.Q @ self.E.T
#         except np.linalg.LinAlgError as e:
#             if self.logger:
#                 self.logger.error(f"Prediction failed due to LinAlgError: {e}")
#             return

#         self.x = x_pred.reshape(-1, 1)
#         self.P = P_pred

#     def correct(self, y, C, R, meas_model):
#         I = np.eye(self.n_states)
#         eps = 1e-5
#         R = R + eps * np.eye(R.shape[0])
#         S = C @ self.P @ C.T + R
#         try:
#             K=self.P @ C.T @ np.linalg.inv(S,np.eye(S.shape[0]))
#         except np.linalg.LinAlgError as e:
#             if self.logger:
#                 self.logger.error(f"Correction failed due to LinAlgError: {e}")
#             return

        
#         y = y.reshape(-1,1)
#         h = meas_model(self.x.flatten()).reshape(-1,1)
#         innov = y - h
#         dx = K @ innov
#         for i in range(3): dx[i,0] = clip(dx[i,0], 1.0)
#         self.x += dx
#         self.P = (I - K @ C) @ self.P @ (I - K @ C).T + K @ R @ K.T
#         self.P = (self.P + self.P.T)/2
        
#         max_vel=0.5
#         max_sway=0.01
#         max_rate=0.1
#         self.x[0,0] = np.clip(self.x[0,0], -max_surge, max_surge)  # Surge
#         self.x[1,0] = np.clip(self.x[1,0], -max_sway, max_sway)   # Sway
#         self.x[2,0] = 0.0  # Force heave to zero for surface vessel
#         self.x[3:6] = np.clip(self.x[3:6], -max_rate, max_rate)  # Angular rates
        
#         for i in [9,10,11]: self.x[i,0] = ssa(self.x[i,0])

# class SimpleEKFNode(Node):
#     def __init__(self):
#         super().__init__('simple_ekf_node')
#         self.create_subscription(Imu, '/sookshma_00/imu/data', self.imu_cb, 10)
#         self.create_subscription(PoseWithCovarianceStamped, '/sookshma_00/uwb', self.uwb_cb, 10)
#         self.create_subscription(Float64, '/sookshma_00/actuator_cmd', self.actuator_cb, 10)
#         self.pub_pose = self.create_publisher(PoseWithCovarianceStamped, '/vessel/pose', 10)
#         self.pub_velocity = self.create_publisher(TwistStamped, '/vessel/velocity', 10)

#         vp, hd = read_input()
#         self.vessel = Vessel(vp, hd, ros_flag=True)
#         self.vessel.reset()
#         self.vessel.current_state[0:3]=0.0
        
#         self.imu_yaw=0.0

#         self.ekf = EKF(sampling_rate=50, n_states=13, n_inp=1, logger=self.get_logger())
#         self.ekf.x=self.vessel.current_state.reshape(-1,1)
#         self.ekf.x[0:3] = 0.0
#         self.eps_pos = 1e-9
#         self.R_imu = np.eye(9) * 1e-5

#         self.latest_imu_z = None
#         self.latest_uwb = None

#         self.create_timer(1/50, self.timer_cb)

#     def imu_cb(self, msg: Imu):
#         q = (msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w)
#         roll, pitch, yaw = quat_to_eul(q)
#         self.imu_yaw = ssa(yaw)
#         gyro = np.array([msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z])
#         accel = np.array([msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z])
#         accel_world=quat_to_rotm(q) @ accel-np.array[0,0,9.81]
#         current_time = self.get_clock().now().nanoseconds / 1e9
#         if self.prev_time is not None:
#             dt = current_time - self.prev_time
#             # Trapezoidal integration
#             vel_from_imu = self.prev_vel + 0.5 * (self.prev_accel + accel_world) * dt
            
#             # Update EKF velocity states with more weight on IMU
#             alpha = 0.7  # Weight for IMU velocity (higher = trust IMU more)
#             self.ekf.x[0:3] = (alpha * vel_from_imu + (1-alpha) * self.ekf.x[0:3]).reshape(-1,1)
#         z = np.hstack([gyro, accel, [roll, pitch, yaw]]).reshape(-1,1)
#         cov_o = msg.orientation_covariance
#         cov_g = msg.angular_velocity_covariance
#         cov_a = msg.linear_acceleration_covariance
#         ovar = [cov_o[0], cov_o[4], cov_o[8]]
#         gvar = [cov_g[0], cov_g[4], cov_g[8]]
#         avar = [cov_a[0], cov_a[4], cov_a[8]]
#         floor = 1e-6
#         ovar = [max(v, floor) for v in ovar]
#         gvar = [max(v, floor) for v in gvar]
#         avar = [max(v, floor) for v in avar]
#         self.R_imu = np.diag(gvar + avar + ovar)
#         self.latest_imu_z = z
#     def actuator_cb(self, msg):
#     # Assuming 'rudder' is the only actuator or the first in the list
#      if "rudder" in msg.actuator_names:
#         index = msg.actuator_names.index("rudder")
#         rudder_deg = msg.actuator_values[index]
#         rudder_rad = np.deg2rad(rudder_deg)
#         self.vessel.delta_c=rudder_rad
#      else:
#         self.get_logger().warn("Rudder actuator not found in actuator_names.")

#     def uwb_cb(self, msg: PoseWithCovarianceStamped):
#         pos = np.array([msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z])
#         self.ekf.x[6:9,0] = pos
#         P = self.ekf.P
#         P[6:9,:] = 0
#         P[:,6:9] = 0
#         P[6:9,6:9] = self.eps_pos * np.eye(3)
#         self.ekf.P = P
#         self.get_logger().debug(f"UWB Update - Position: {pos}")
#     def timer_cb(self):
#         #self.vessel.step()
#         rudder=self.vessel.delta_c
#         u= np.array([rudder])
#         self.ekf.predict(u, self.vessel.vessel_ode)
   
        
        
#         # Add debug logging for state consistency
#         if self.get_logger().get_effective_level() <= rclpy.logging.LoggingSeverity.DEBUG:
#             self.get_logger().debug(
#                 f"State check - Pos: ({self.ekf.x[6,0]:.2f}, {self.ekf.x[7,0]:.2f}, {self.ekf.x[8,0]:.2f}), "
#                 f"Vel: ({self.ekf.x[0,0]:.2f}, {self.ekf.x[1,0]:.2f}, {self.ekf.x[2,0]:.2f})"
#             )

#         if self.latest_imu_z is not None:
#             def h_imu(x):
#                 rates = x[3:6]
#                 deriv = self.vessel.vessel_ode(0, x)
#                 accel = deriv[0:3]
#                 model_accel=deriv[0:3]
#                 alpha=0.8
#                 accel = alpha*accel + (1-alpha)*model_accel
#                 accel[1]=0

#                 eul = x[9:12]
#                 yaw= ssa(eul[2])
#                 return np.hstack([rates, accel, att])

#             try:
#                 C = self.ekf.jacobian(h_imu, self.ekf.x.flatten())
#                 self.ekf.correct(self.latest_imu_z, C, self.R_imu, h_imu)
#                 self.ekf.x[1,0]=.01
#             except np.linalg.LinAlgError as e:
#                 self.get_logger().error(f"IMU update failed due to LinAlgError: {e}") 



#         uvw = self.ekf.x[0:3, 0]
#         eul = self.ekf.x[9:12, 0]
#         R = eul_to_rotm(eul)
    
#         vel_world = R @ uvw

#         # Step 4: Validate velocities
#         max_valid_vel = 2.0
#         if np.any(np.abs(vel_world) > max_valid_vel):
#             self.get_logger().warn(f"Unrealistic velocity detected: {vel_world}")
#             vel_world = np.clip(vel_world, -max_valid_vel, max_valid_vel)
        
#         vx, vy, vz = vel_world
        
#         # Step 5: Debug logging
#         if self.get_logger().get_effective_level() <= rclpy.logging.LoggingSeverity.DEBUG:
#             self.get_logger().debug(
#                 f"State check - Pos: ({self.ekf.x[6,0]:.2f}, {self.ekf.x[7,0]:.2f}, {self.ekf.x[8,0]:.2f}), "
#                 f"Vel: ({self.ekf.x[0,0]:.2f}, {self.ekf.x[1,0]:.2f}, {self.ekf.x[2,0]:.2f})"
#             )

#         out = PoseWithCovarianceStamped()
#         out.header.stamp = self.get_clock().now().to_msg()
#         out.header.frame_id = 'world'
#         out.pose.pose.position.x = float(self.ekf.x[6,0])
#         out.pose.pose.position.y = float(self.ekf.x[7,0])
#         out.pose.pose.position.z = float(self.ekf.x[8,0])
#         self.yaw = float(self.ekf.x[11,0])
        
#         # Convert to quaternion for compatibility
#         qx, qy, qz, qw = eul_to_quat([0.0, 0.0, self.yaw])  # Only yaw, no roll/pitch
        
#         out.pose.pose.orientation.x = qx
#         out.pose.pose.orientation.y = qy
#         out.pose.pose.orientation.z = self.yaw
#         out.pose.pose.orientation.w = qw
        
#         self.pub_pose.publish(out)
#         uvw = self.ekf.x[0:3, 0]
#         eul = self.ekf.x[9:12, 0]
#         R = eul_to_rotm(eul)
#         vel_world = R @ uvw
#         vx, vy, vz = vel_world
#         u_body = self.ekf.x[0,0]
#         v_body = self.ekf.x[1,0]
#         yaw_    = self.ekf.x[11,0]
#         self.get_logger().info(
#             f"Body-frame: u={u_body:.3f} m/s, v={v_body:.3f} m/s, yaw={yaw_*180/np.pi:.1f}°"
#         )


#         # Log velocity (optional)
#         #self.get_logger().info(f"World-frame velocity: vx = {vx:.3f}, vy = {vy:.3f}, vz = {vz:.3f}")
#         # Get body-frame velocities directly from EKF state
#         u = self.ekf.x[0,0]  # surge velocity
#         v = self.ekf.x[1,0]  # sway velocity
#         w = self.ekf.x[2,0]  # heave velocity
#         p = self.ekf.x[3,0]  # roll rate
#         q = self.ekf.x[4,0]  # pitch rate
#         r = self.ekf.x[5,0]  # yaw rate

#         # Publish body-frame velocity
#         vel_msg = TwistStamped()
#         vel_msg.header.stamp = self.get_clock().now().to_msg()
#         vel_msg.header.frame_id = 'vessel'  # Changed to vessel frame
#         vel_msg.twist.linear.x = float(u)   # surge
#         vel_msg.twist.linear.y = float(v)   # sway
#         vel_msg.twist.linear.z = float(w)   # heave
#         vel_msg.twist.angular.x = float(p)  # roll rate
#         vel_msg.twist.angular.y = float(q)  # pitch rate
#         vel_msg.twist.angular.z = float(r)  # yaw rate
#         self.pub_velocity.publish(vel_msg)

#         # Log body-frame velocities
#         self.get_logger().info(
#             f"Body-frame velocity: surge = {u:.3f}, sway = {v:.3f}, heave = {w:.3f} m/s"
#         )

# def main(args=None):
#     rclpy.init(args=args)
#     node = SimpleEKFNode()
#     rclpy.spin(node)
#     rclpy.shutdown()
# import rclpy
# from rclpy.node import Node
# from sensor_msgs.msg import Imu
# from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
# from std_msgs.msg import Float64
# import numpy as np
# import sys

# sys.path.append('/workspaces/mavlab/')

# from ros2_ws.src.student.tut_03.read_input import read_input
# from ros2_ws.src.student.tut_03.class_vessel import Vessel
# from ros2_ws.src.student.tut_03.simulate import simulate
# from ros2_ws.src.student.tut_03.module_kinematics import eul_to_quat, eul_to_rotm, quat_to_eul, rotm_to_eul, ssa, clip

# class EKF:
#     def __init__(self, sampling_rate, n_states=13, n_inp=1, logger=None):
#         self.dt = 1.0 / sampling_rate
#         self.n_states = n_states
#         self.n_inp = n_inp
#         self.x = np.zeros((n_states, 1))
#         self.P = np.eye(n_states) * 0.01
#         self.E = np.eye(n_states)
#         eps = 1e-7
#         self.Q = eps * np.eye(n_states)
#         self.logger = logger

#     def jacobian(self, fun, x0):
#         x0 = x0.flatten()
#         f0 = fun(x0)
#         m, n = f0.size, x0.size
#         J = np.zeros((m, n))
#         eps = 1e-6
#         for i in range(n):
#             dx = np.zeros(n)
#             dx[i] = eps
#             f1 = fun(x0 + dx)
#             f2 = fun(x0 - dx)
#             J[:, i] = (f1 - f2) / (2 * eps)
#         return J

#     def predict(self, u, plant_model):
#         x0 = self.x.flatten()
#         dt = self.dt
#         f = lambda t, x: plant_model(t, x, u)
#         k1 = plant_model(0, x0)
#         k2 = plant_model(dt/2, x0 + dt/2 * k1)
#         k3 = plant_model(dt/2, x0 + dt/2 * k2)
#         k4 = plant_model(dt, x0 + dt * k3)
#         x_pred = x0 + dt/6 * (k1 + 2*k2 + 2*k3 + k4)
#         F = self.jacobian(lambda x: f(0, x), x_pred)

#         try:
#             P_pred = F @ self.P @ F.T + self.E @ self.Q @ self.E.T
#         except np.linalg.LinAlgError as e:
#             if self.logger:
#                 self.logger.error(f"Prediction failed due to LinAlgError: {e}")
#             return

#         self.x = x_pred.reshape(-1, 1)
#         self.P = P_pred

#     def correct(self, y, C, R, meas_model):
#         I = np.eye(self.n_states)
#         eps = 1e-5
#         R = R + eps * np.eye(R.shape[0])
#         S = C @ self.P @ C.T + R
#         try:
#             U, s, Vh = np.linalg.svd(S)
#             S_inv = Vh.T @ np.diag(1.0 / s) @ U.T
#         except np.linalg.LinAlgError as e:
#             if self.logger:
#                 self.logger.error(f"Correction failed due to LinAlgError: {e}")
#             return

#         K = self.P @ C.T @ S_inv
#         y = y.reshape(-1,1)
#         h = meas_model(self.x.flatten()).reshape(-1,1)
#         innov = y - h
#         dx = K @ innov
#         for i in range(3):
#             dx[i,0] = clip(dx[i,0], 1.0)
#         self.x += dx
#         self.P = (I - K @ C) @ self.P @ (I - K @ C).T + K @ R @ K.T
#         self.P = (self.P + self.P.T)/2
#         max_vel=0.5
#         max_rate=0.1
#         self.x[0:3] = np.clip(self.x[0:3], -max_vel, max_vel)
#         self.x[3:6] = np.clip(self.x[3:6], -max_rate, max_rate)
#         for i in [9,10,11]:
#             self.x[i,0] = ssa(self.x[i,0])

# class SimpleEKFNode(Node):
#     def __init__(self):
#         super().__init__('simple_ekf_node')
#         self.create_subscription(Imu, '/sookshma_00/imu/data', self.imu_cb, 10)
#         self.create_subscription(PoseWithCovarianceStamped, '/sookshma_00/uwb', self.uwb_cb, 10)
#         self.create_subscription(Float64, '/sookshma_00/actuator_cmd', self.actuator_cb, 10)
#         self.pub_pose = self.create_publisher(PoseWithCovarianceStamped, '/vessel/pose', 10)
#         self.pub_velocity = self.create_publisher(TwistStamped, '/vessel/velocity', 10)

#         vp, hd = read_input()
#         self.vessel = Vessel(vp, hd, ros_flag=True)
#         self.vessel.reset()

#         self.ekf = EKF(sampling_rate=50, n_states=13, n_inp=1, logger=self.get_logger())
#         self.ekf.x = self.vessel.current_state.reshape(-1,1)

#         self.R_imu = np.eye(9) * 1e-5
#         self.latest_imu_z = None
#         self.latest_uwb = None

#         self.create_timer(1/50, self.timer_cb)

#     def imu_cb(self, msg: Imu):
#         q = (msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w)
#         roll, pitch, yaw = quat_to_eul(q)
#         gyro = np.array([msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z])
#         accel = np.array([msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z])
#         accel[2] += 9.81
#         z = np.hstack([gyro, accel, [roll, pitch, yaw]]).reshape(-1,1)
#         self.latest_imu_z = z

#     def uwb_cb(self, msg: PoseWithCovarianceStamped):
#         pos = np.array([
#             msg.pose.pose.position.x,
#             msg.pose.pose.position.y,
#             msg.pose.pose.position.z
#         ]).reshape(-1,1)
#         self.latest_uwb = pos

#     def actuator_cb(self, msg):
#         if "rudder" in msg.actuator_names:
#             index = msg.actuator_names.index("rudder")
#             rudder_deg = msg.actuator_values[index]
#             rudder_rad = np.deg2rad(rudder_deg)
#             self.vessel.current_state[12] = rudder_rad

#     def timer_cb(self):
#         self.vessel.step()
#         rudder = self.vessel.current_state[12]
#         u = np.array([rudder])
#         self.ekf.predict(u, self.vessel.vessel_ode)

#         # IMU correction
#         if self.latest_imu_z is not None:
#             def h_imu(x):
#                 rates = x[3:6]
#                 deriv = self.vessel.vessel_ode(0, x)
#                 accel = deriv[0:3]
#                 att = x[9:12]
#                 return np.hstack([rates, accel, att])
#             C_imu = self.ekf.jacobian(h_imu, self.ekf.x.flatten())
#             try:
#                 self.ekf.correct(self.latest_imu_z.flatten(), C_imu, self.R_imu, h_imu)
#             except np.linalg.LinAlgError as e:
#                 self.get_logger().error(f"IMU correction error: {e}")

#         # UWB correction
#         if self.latest_uwb is not None:
#             def h_uwb(x):
#                 return x[6:9]
#             C_uwb = np.zeros((3, self.ekf.n_states))
#             C_uwb[:, 6:9] = np.eye(3)
#             R_uwb = np.eye(3) * 0.005  # adjust if needed
#             try:
#                 self.ekf.correct(self.latest_uwb.flatten(), C_uwb, R_uwb, h_uwb)
#             except np.linalg.LinAlgError as e:
#                 self.get_logger().error(f"UWB correction error: {e}")

#         # Publish estimated pose
#         out = PoseWithCovarianceStamped()
#         out.header.stamp = self.get_clock().now().to_msg()
#         out.header.frame_id = 'world'
#         out.pose.pose.position.x = float(self.ekf.x[6,0])
#         out.pose.pose.position.y = float(self.ekf.x[7,0])
#         out.pose.pose.position.z = float(self.ekf.x[8,0])
#         self.pub_pose.publish(out)

#         # Publish body velocity
#         u = self.ekf.x[0,0]
#         v = self.ekf.x[1,0]
#         w = self.ekf.x[2,0]
#         p = self.ekf.x[3,0]
#         q = self.ekf.x[4,0]
#         r = self.ekf.x[5,0]

#         vel_msg = TwistStamped()
#         vel_msg.header.stamp = self.get_clock().now().to_msg()
#         vel_msg.header.frame_id = 'vessel'
#         vel_msg.twist.linear.x = float(u)
#         vel_msg.twist.linear.y = float(v)
#         vel_msg.twist.linear.z = float(w)
#         vel_msg.twist.angular.x = float(p)
#         vel_msg.twist.angular.y = float(q)
#         vel_msg.twist.angular.z = float(r)
#         self.pub_velocity.publish(vel_msg)

#         self.get_logger().info(
#             f"Surge: {u:.3f} m/s | Sway: {v:.3f} m/s | Heave: {w:.3f} m/s"
#         )

# def main(args=None):
#     rclpy.init(args=args)
#     node = SimpleEKFNode()
#     rclpy.spin(node)
#     rclpy.shutdown()
# import rclpy
# from rclpy.node import Node
# from sensor_msgs.msg import Imu
# from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
# from std_msgs.msg import Float64
# import numpy as np
# from scipy.linalg import inv

# # adjust your python path as needed
# import sys
# sys.path.append('/workspaces/mavlab/')

# from ros2_ws.src.student.tut_03.read_input import read_input
# from ros2_ws.src.student.tut_03.class_vessel import Vessel
# from ros2_ws.src.student.tut_03.module_kinematics import (
#     eul_to_quat, eul_to_rotm, quat_to_eul, ssa
# )


# def clip(x, limit):
#     return np.clip(x, -limit, limit)

# class EKF:
#     def __init__(self, sampling_rate, n_states=13, n_inp=1, logger=None):
#         self.dt = 1.0 / sampling_rate
#         self.n_states = n_states
#         self.n_inp = n_inp
#         self.x = np.zeros((n_states, 1))
#         self.P = np.eye(n_states) * 0.01
#         self.logger = logger
#         # process noise Q
#         dt = self.dt
#         self.Q = np.zeros((n_states, n_states))
#         q_acc = (0.2)**2 * dt**2   # unmodeled accel
#         q_pos = (0.05)**2          # position drift
#         # velocity
#         q_acc_sur = q_acc
#         q_acc_sway = q_acc * 0.1   # reduce trust in sway drift
#         self.Q[0,0] = q_acc_sur
#         self.Q[1,1] = q_acc_sway
#         self.Q[2,2] = q_acc
# # position
#         self.Q[6,6] = self.Q[7,7] = self.Q[8,8] = q_pos
#         # small for other states
#         for i in [3,4,5,9,10,11,12]:
#             self.Q[i,i] = 1e-6

#     def jacobian(self, fun, x0):
#         x0 = x0.flatten()
#         f0 = fun(x0)
#         m, n = f0.size, x0.size
#         J = np.zeros((m, n))
#         eps = 1e-6
#         for i in range(n):
#             dx = np.zeros(n)
#             dx[i] = eps
#             J[:, i] = (fun(x0 + dx) - fun(x0 - dx)) / (2 * eps)
#         return J

#     def predict(self, u, plant_model):
#         x0 = self.x.flatten()
#         dt = self.dt
#         f = lambda t, x: plant_model(t, x, u)
#         # RK4
#         k1 = f(0, x0)
#         k2 = f(dt/2, x0 + dt/2 * k1)
#         k3 = f(dt/2, x0 + dt/2 * k2)
#         k4 = f(dt, x0 + dt * k3)
#         x_pred = x0 + dt/6 * (k1 + 2*k2 + 2*k3 + k4)
#         F = self.jacobian(lambda x: plant_model(0, x, u), x_pred)

#         self.x = x_pred.reshape(-1, 1)
#         P_pred = F @ self.P @ F.T + self.Q
#         self.P = (P_pred + P_pred.T)/2

#     def correct(self, y, C, R, meas_model):
#         I = np.eye(self.n_states)
#         # add small R floor
#         R += 1e-6 * np.eye(R.shape[0])
#         S = C @ self.P @ C.T + R
#         K = self.P @ C.T @ inv(S)
#         # innovation
#         y = y.reshape(-1,1)
#         h = meas_model(self.x.flatten()).reshape(-1,1)
#         innov = y - h
#         # clamp yaw innovation
#         innov[-1,0] = np.clip(innov[-1,0], -0.1, 0.1)
#         dx = K @ innov
#         self.x += dx
#         # clamp states
#         max_surge = 1.0
#         max_sway  = 0.2
#         max_rate  = 0.5
#         self.x[0,0] = clip(self.x[0,0], max_surge)
#         self.x[1,0] = clip(self.x[1,0], max_sway)
#         self.x[2,0] = 0.0
#         self.x[3:6] = np.clip(self.x[3:6], -max_rate, max_rate)
#         self.x[9:12] = ssa(self.x[9:12])
#         # covariance update
#         self.P = (I - K @ C) @ self.P @ (I - K @ C).T + K @ R @ K.T
#         self.P = (self.P + self.P.T)/2

# class SimpleEKFNode(Node):
#     def __init__(self):
#         super().__init__('simple_ekf_node')
#         self.sub_imu = self.create_subscription(Imu, '/sookshma_00/imu/data', self.imu_cb, 10)
#         self.sub_uwb = self.create_subscription(PoseWithCovarianceStamped, '/sookshma_00/uwb', self.uwb_cb, 10)
#         self.sub_act = self.create_subscription(Float64, '/sookshma_00/actuator_cmd', self.actuator_cb, 10)
#         self.pub_pose = self.create_publisher(PoseWithCovarianceStamped, '/vessel/pose', 10)
#         self.pub_vel  = self.create_publisher(TwistStamped, '/vessel/velocity', 10)
#         self.pub_yaw  = self.create_publisher(Float64, '/vessel/yaw', 10)
#         vp, hd = read_input()
#         self.vessel = Vessel(vp, hd, ros_flag=True)
#         self.vessel.reset()
#         self.vessel.current_state[:3] = 0.0

#         # IMU integration buffers
#         self.prev_time  = None
#         self.prev_vel   = np.zeros(3)
#         self.prev_accel = np.zeros(3)
#         self.latest_imu_z = None
#         self.R_imu = np.eye(9)

#         self.ekf = EKF(sampling_rate=50, n_states=13, n_inp=1, logger=self.get_logger())
#         self.ekf.x = self.vessel.current_state.reshape(-1,1)

#         self.create_timer(1/50, self.timer_cb)

#     def imu_cb(self, msg: Imu):
#         # orientation
#         q = (msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w)
#         roll, pitch, raw_yaw = quat_to_eul(q)
#         # low-pass yaw
#         if not hasattr(self, '_yaw_filt'):
#             self._yaw_filt = raw_yaw
#         self._yaw_filt = 0.9 * self._yaw_filt + 0.1 * raw_yaw
#         yaw = self._yaw_filt
#         # accel
#         accel_body = np.array([msg.linear_acceleration.x,
#                                msg.linear_acceleration.y,
#                                msg.linear_acceleration.z])
#         accel_world = eul_to_rotm([roll, pitch, yaw]) @ accel_body - np.array([0,0,9.81])

#         # integrate
#         t = self.get_clock().now().nanoseconds / 1e9
#         if self.prev_time is not None:
#             dt = t - self.prev_time
#             vel_imu = self.prev_vel + 0.5*(self.prev_accel + accel_world)*dt
#             # adaptive blend
#             q_vel = self.ekf.Q[0,0]
#             r_acc = self.R_imu[3,3]
#             alpha = np.clip(q_vel/(q_vel+r_acc), 0.1, 0.9)
#             self.ekf.x[0:3] = (alpha*vel_imu + (1-alpha)*self.ekf.x[0:3].flatten()).reshape(-1,1)
#         self.prev_time  = t
#         self.prev_vel   = vel_imu if 'vel_imu' in locals() else self.prev_vel
#         self.prev_accel = accel_world

#         # gyro
#         gyro = np.array([msg.angular_velocity.x,
#                          msg.angular_velocity.y,
#                          msg.angular_velocity.z])
#         # measurement vector
#         z = np.hstack([gyro, accel_world, [roll, pitch, yaw]]).reshape(-1,1)
#         # build R_imu from sensor specs
#         σg = 0.001
#         σa = [0.3,0.3,0.1]
#         σatt = [np.sqrt(msg.orientation_covariance[0]),
#                 np.sqrt(msg.orientation_covariance[4]),
#                 np.sqrt(msg.orientation_covariance[8])]
#         self.R_imu = np.diag([σg**2,σg**2,σg**2,
#                               σa[0]**2,σa[1]**2,σa[2]**2,
#                               σatt[0]**2,σatt[1]**2,σatt[2]**2])
#         self.latest_imu_z = z

#     def actuator_cb(self, msg: Float64):
#         self.vessel.delta_c = msg.data

#     def uwb_cb(self, msg: PoseWithCovarianceStamped):
#         pos = np.array([msg.pose.pose.position.x,
#                         msg.pose.pose.position.y,
#                         msg.pose.pose.position.z])
#         self.ekf.x[6:9,0] = pos
#         P = self.ekf.P.copy()
#         P[6:9,:] = 0; P[:,6:9] = 0
#         P[6:9,6:9] = 1e-6*np.eye(3)
#         self.ekf.P = P

#     def timer_cb(self):
#         u = np.array([self.vessel.delta_c])
#         self.ekf.predict(u, self.vessel.vessel_ode)

#         if self.latest_imu_z is not None:
#             def h_imu(x):
#                 rates = x[3:6]
#                 deriv = self.vessel.vessel_ode(0, x, u)
#                 accel = deriv[0:3]
#                 att   = x[9:12]
#                 return np.hstack([rates, accel, att])
#             C = self.ekf.jacobian(h_imu, self.ekf.x.flatten())
#             self.ekf.correct(self.latest_imu_z, C, self.R_imu, h_imu)

#         # publish pose
#         pose = PoseWithCovarianceStamped()
#         pose.header.stamp = self.get_clock().now().to_msg()
#         pose.header.frame_id = 'world'
#         pose.pose.pose.position.x = float(self.ekf.x[6,0])
#         pose.pose.pose.position.y = float(self.ekf.x[7,0])
#         pose.pose.pose.position.z = float(self.ekf.x[8,0])
#         #qx,qy,qz,qw = eul_to_quat([float(self.ekf.x[9,0]),float(self.ekf.x[10,0]),float(self.ekf.x[11,0])])
#         yaw_vel=float(self.ekf.x[11,0])
#         pose.pose.pose.orientation.x = 0
#         pose.pose.pose.orientation.y = qy
#         pose.pose.pose.orientation.z = yaw_vel
#         pose.pose.pose.orientation.w = 0
#         self.pub_pose.publish(pose)

#         # publish velocity
#         vel = TwistStamped()
#         vel.header.stamp = pose.header.stamp
#         vel.header.frame_id = 'vessel'
#         vel.twist.linear.x  = float(self.ekf.x[0,0])
#         vel.twist.linear.y  = float(self.ekf.x[1,0])
#         vel.twist.linear.z  = float(self.ekf.x[2,0])
#         vel.twist.angular.x = float(self.ekf.x[3,0])
#         vel.twist.angular.y = float(self.ekf.x[4,0])
#         vel.twist.angular.z = float(self.ekf.x[5,0])
#         self.pub_vel.publish(vel)
#         yaw_msg = Float64()
#         yaw_msg.data = float(self.ekf.x[11,0])
#         self.pub_yaw.publish(yaw_msg)

#         self.get_logger().info(f"u={self.ekf.x[0,0]:.3f}, v={self.ekf.x[1,0]:.3f}, yaw={float(self.ekf.x[11,0])*57.3:.1f}°")


# def main(args=None):
#     rclpy.init(args=args)
#     node = SimpleEKFNode()
#     rclpy.spin(node)
#     rclpy.shutdown()
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, Imu
from std_msgs.msg import String
from geometry_msgs.msg import Vector3
#from interfaces.msg import EstimatedState
from nav_msgs.msg import Odometry
from interfaces.msg import Actuator
from std_msgs.msg import String
import numpy as np
from scipy.spatial.transform import Rotation
from math import sin, cos
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from geometry_msgs.msg import Point, Vector3, Pose, Quaternion, Twist, PoseWithCovarianceStamped

#import pyproj


def quaternion_to_euler(quat):
    """
    Converts a quaternion (x, y, z, w) to Euler angles (roll, pitch, yaw).

    Args:
        x (float): Quaternion x component.
        y (float): Quaternion y component.
        z (float): Quaternion z component.
        w (float): Quaternion w component.

    Returns:
        tuple: (roll, pitch, yaw) in radians.
    """
    x, y, z, w = quat
    # Roll (x-axis rotation)
    t0 = 2.0 * (w * x + y * z)
    t1 = 1.0 - 2.0 * (x * x + y * y)
    roll = np.arctan2(t0, t1)

    # Pitch (y-axis rotation)
    t2 = 2.0 * (w * y - z * x)
    t2 = np.clip(t2, -1.0, 1.0)  # Clamp to avoid numerical errors
    pitch = np.arcsin(t2)

    # Yaw (z-axis rotation)
    t3 = 2.0 * (w * z + x * y)
    t4 = 1.0 - 2.0 * (y * y + z * z)
    yaw = np.arctan2(t3, t4)

    return roll, pitch, yaw


class SimpleEKFNode(Node):
    def __init__(self):
        super().__init__('simple_ekf_node')
        
        self.x = np.zeros((6, 1))
        self.P = np.eye(6) * 1000
        self.Q = np.diag([0.1, 0.1, 0.1, 0.1, 0.1, 0.1])
        self.R_uwb = np.diag([1.0, 1.0])
        self.R_imu = np.diag([0.1, 0.1])
        self.last_time = None
        self.rudder = 0.0
        self.propeller = 0.0
        self.time_stamp = None
        self.status = None
        self.quat = None    
        
        # Origin for uwb conversion
        self.origin = None
        
        
        self.uwb_sub = self.create_subscription(
            Vector3,
            '/sookshma_00/uwb/loc',
            self.uwb_callback,
            10)
            
        self.imu_sub = self.create_subscription(
            Imu,
            '/sookshma_00/imu/data',
            self.imu_callback,
            10)
            
        self.actuator_sub = self.create_subscription(
            String,
            '/sookshma/thrust_monitor',
            self.actuator_callback,
            10)
        # self.status_sub = self.create_subscription(
        #     String,  # Subscribe to String messages
        #     '/sookshma/current_status',  # Updated topic
        #     self.status_callback,  # New callback method
        #     10)

        # self.actuator_sub =  self.create_subscription(
        #     String,  # Change to String since we are subscribing to a String message
        #     '/sookshma/thrust_command',  # Updated topic
        #     self.actuator_callback,  # New callback method
        #     10)


                # QoS Profile: Best Effort, Keep only the latest message
        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        # self.state_pub = self.create_publisher(
        #     EstimatedState,
        #     '~/state_estimate',  # debug topic 
        #     10
        #     # qos_profile
        # )
        self.odom_pub = self.create_publisher(Odometry,
         '/er/odometry', 10)

                # Create a timer for publishing state at 10Hz (0.1 seconds)
        self.publish_rate = 10.0  # Hz
        self.publish_timer = self.create_timer(
            1.0/self.publish_rate,  # seconds
            self.timer_callback
        )
        
        self.state_updated = False

    def timer_callback(self):
        """Callback function for the timer that publishes state at a fixed rate."""
        if self.state_updated:
            self.publish_state()
            self.state_updated = False

    # def uwb_to_xy_ENU(self, origin_lat, origin_long, goal_lat, goal_long):
    #     geodesic = pyproj.Geod(ellps='WGS84')
    #     azimuth, back_azimuth, distance = geodesic.inv(origin_long, origin_lat, goal_long, goal_lat)
    #     azimuth = np.radians(azimuth)
    #     y = np.cos(azimuth) * distance
    #     x = np.sin(azimuth) * distance
    #     return x, y

    def predict(self, dt):
        F = np.eye(6)
        F[3,0] = dt * cos(self.x[5,0]) # u contr in X
        F[3,1] = -dt * sin(self.x[5,0]) # v in X
        F[4,0] = dt * sin(self.x[5,0]) # u in Y
        F[4,1] = dt * cos(self.x[5,0]) # v in Y 
        # self.get_logger().info(f"x : {F}")
        
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + self.Q

    def update_uwb(self, x, y):
        # if self.origin is None:
        #     self.origin_x = 0
        #     self.origin_y = 0
        #     return
        
        # Transform measurements to be relative to the stored origin
        # x_relative = x - self.origin_x
        # y_relative = y - self.origin_y
        
        measured_pos = np.array([[x], [y]])
        
        H = np.zeros((2, 6))
        H[0,3] = 1.0
        H[1,4] = 1.0
        
        self.update(measured_pos, H, self.R_uwb)

    def update_imu(self, r, psi):
        measured_imu = np.array([[r], [psi]])
        
        H = np.zeros((2, 6))
        H[0,2] = 1.0
        H[1,5] = 1.0
        
        self.update(measured_imu, H, self.R_imu)

    def update(self, z, H, R):
        y = z - H @ self.x
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.P = (np.eye(6) - K @ H) @ self.P

    def uwb_callback(self, msg):
        current_time = self.get_clock().now().nanoseconds / 1e9
        

        # x_ned, y_ned, z = self.eul_to_rotm([
        #          #0, 0, 0
        #         np.pi, 0, -np.pi/2
        #     ])@np.array([msg.x, msg.y, 0])

        if self.last_time is not None:
            dt = current_time - self.last_time
        
            self.predict(dt)
            
        self.update_uwb(msg.x, msg.y)
        # self.update_uwb(msg.x, msg.y)
        # self.get_logger().info(f"x {x_ned} y {y_ned}")
        # self.get_logger().info(f"x {msg.x} y {msg.y}")
        self.last_time = current_time
        self.state_updated = True 
        # self.publish_state()

    def imu_callback(self, msg):
        self.time_stamp = msg.header.stamp
        current_time = self.get_clock().now().nanoseconds / 1e9
        
        if self.last_time is not None:
            dt = current_time - self.last_time
            
            self.predict(dt)
        
        quat = [msg.orientation.x, msg.orientation.y, 
                msg.orientation.z, msg.orientation.w]
        self.quat = quat
        # euler = Rotation.from_quat(quat).as_euler('zyx')
        euler = quaternion_to_euler(quat)
        psi = euler[2]
        #self.get_logger().info(f"KF psi {psi*180/np.pi}")
        self.get_logger().info(f"KF psi {psi*180/np.pi:.2f}°, surge = {self.x[0, 0]:.3f} m/s, sway = {self.x[1, 0]:.3f} m/s")
        r = msg.angular_velocity.z
        
        self.update_imu(r, psi)
        self.last_time = current_time
        self.state_updated = True 
        # self.publish_state()


    def status_callback(self, msg):

        self.status = int(msg.data)

    def actuator_callback(self, msg):
        # if self.status==1:
            # Parse the thrust_command_msg.data to extract propeller and rudder values
        data_parts = msg.data.split(',')
        self.propeller = float(data_parts[0].split(':')[1])  # Extract propeller value
        self.rudder = float(data_parts[1].split(':')[1])      # Extract rudder value
        # elif self.status==0:
            # If no valid data, set propeller and rudder to zero
            # self.propeller = -100.0
            # self.rudder = -100.0


        # data_parts = msg.data.split(',')
        # self.propeller = float(data_parts[0].split(':')[1])  # Extract propeller value
        # self.rudder = float(data_parts[1].split(':')[1])      # Extract rudder value

        # self.rudder = msg.rudder 
        # self.propeller = msg.propeller


    def eul_to_rotm(self, eul, order='ZYX', deg=False):
        if deg:
            eul = np.radians(eul)
        
        phi, theta, psi = eul  # Roll, Pitch, Yaw

        # Rotation about Z-axis (Yaw)
        R_z = np.array([
            [np.cos(psi), -np.sin(psi), 0],
            [np.sin(psi), np.cos(psi), 0],
            [0, 0, 1]
        ])

        # Rotation about Y-axis (Pitch)
        R_y = np.array([
            [np.cos(theta), 0, np.sin(theta)],
            [0, 1, 0],
            [-np.sin(theta), 0, np.cos(theta)]
        ])

        # Rotation about X-axis (Roll)
        R_x = np.array([
            [1, 0, 0],
            [0, np.cos(phi), -np.sin(phi)],
            [0, np.sin(phi), np.cos(phi)]
        ])

        # Combined rotation matrix: ZYX order
        rotm = R_z @ R_y @ R_x

        return rotm

    def publish_odom(self):
        position = [ float(self.x[3, 0]),  float(self.x[4, 0])]
        quat = self.quat 
        odom_msg = Odometry() 
        odom_msg.header.stamp = self.get_clock().now().to_msg()
        odom_msg.header.frame_id = 'NED'
        odom_msg.pose.pose.position = Point(x=float(position[0]), y= float(position[1]), z=0.0)
        # quat = self.eul_to_quat([0.0, 0.0, float(self.x[5, 0])])
        if self.quat:odom_msg.pose.pose.orientation = Quaternion(x=quat[1], y=quat[2], z=quat[3], w=quat[0])
        odom_msg.twist.twist.angular.z = float(self.x[2, 0])
        self.odom_pub.publish(odom_msg)


    def publish_state(self):
        # msg = EstimatedState()
        
        # msg.header.frame_id = 'kf'
        # msg.header.stamp = self.get_clock().now().to_msg()
        # msg.u = float(self.x[0, 0])
        # msg.v = float(self.x[1, 0])
        # msg.r = float(self.x[2, 0])
        # msg.x = float(self.x[3, 0])
        # msg.y = float(self.x[4, 0])
        # msg.heading = float(self.x[5, 0])
        # msg.propeller = self.propeller
        # msg.rudder = self.rudder
        # self.get_logger().info(f"x {float(self.x[3, 0])} y {float(self.x[4, 0])}")
            
        # self.state_pub.publish(msg)
        self.publish_odom()

    # Compute quaternion from euler angles
    def eul_to_quat(self, eul, order='ZYX', deg=False):
        quat = np.zeros(4, dtype=float)

        if order != 'ZYX':
            raise ValueError('Any order other than ZYX is not currently available!')

        # Write your code here

        if order == 'ZYX':
            
            if deg:
                phi = eul[0] * np.pi / 180
                theta = eul[1] * np.pi / 180
                psi = eul[2] * np.pi / 180
            else:
                phi = eul[0]
                theta = eul[1]
                psi = eul[2]

            quat[0] = np.cos(psi/2) * np.cos(theta/2) * np.cos(phi/2) + np.sin(psi/2) * np.sin(theta/2) * np.sin(phi/2)
            quat[1] = np.cos(psi/2) * np.cos(theta/2) * np.sin(phi/2) - np.sin(psi/2) * np.sin(theta/2) * np.cos(phi/2)
            quat[2] = np.sin(psi/2) * np.cos(theta/2) * np.sin(phi/2) + np.cos(psi/2) * np.sin(theta/2) * np.cos(phi/2)
            quat[3] = np.sin(psi/2) * np.cos(theta/2) * np.cos(phi/2) - np.cos(psi/2) * np.sin(theta/2) * np.sin(phi/2)

            quat = quat / np.linalg.norm(quat)

        return quat

def main():
    rclpy.init()
    node = SimpleEKFNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
