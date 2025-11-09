import casadi as ca
import numpy as np
from typing import Dict, Optional, List

from scipy.integrate import solve_ivp

import sys
sys.path.append('workspaces/mavlab/ros2_ws/src/mpc_apolonius')
from casadi_module_kinematics import Smat, eul_to_rotm, eul_rate_matrix


from module_dynamics import coriolis_matrix

from typing import Dict
import casadi as ca
import numpy as np

class Vessel:
    """
    CasADi symbolic vessel model for marine dynamics.
    State vector x = [u, v, w, p, q, r, x, y, z, phi, theta, psi, delta]
    Control vector u = [delta_c]
    """

    def __init__(self, vessel_params: Dict, hydrodynamic_data: Dict,ros_flag: bool = False):
        self.ros_flag = ros_flag
        self.params = vessel_params
        self.hydro = hydrodynamic_data
        self.dt = vessel_params['time_step']
        self.Tmax = vessel_params['sim_time']
        self.g = vessel_params['g']
        self.rho = vessel_params['rho'] 
        self.L = vessel_params['L']
        self.U = vessel_params['U']
        
        # Mass parameters
        self.mass = vessel_params['mass']
        self.cog = vessel_params['cog']
        self.gyration = np.array(vessel_params['gyration'])

        # Generate mass matrix
        self._generate_mass_matrix()

        # Dimensionalization flag
        self.dim_flag = hydrodynamic_data.get('dim_flag', False) 
        

        # Extract hydrodynamic coefficients
        self.X_u = hydrodynamic_data.get('X_u', 0.0)
        self.X_ud = hydrodynamic_data.get('X_ud', 0.0)
        self.Y_v = hydrodynamic_data.get('Y_v', 0.0)
        self.Y_vd = hydrodynamic_data.get('Y_vd', 0.0)
        self.Y_r = hydrodynamic_data.get('Y_r', 0.0)
        self.Y_rd = hydrodynamic_data.get('Y_rd', 0.0)
        self.N_v = hydrodynamic_data.get('N_v', 0.0)
        self.N_vd = hydrodynamic_data.get('N_vd', 0.0)
        self.N_r = hydrodynamic_data.get('N_r', 0.0)
        self.N_rd = hydrodynamic_data.get('N_rd', 0.0)
        self.Y_delta = hydrodynamic_data.get('Y_delta', 0.0)
        self.N_delta = hydrodynamic_data.get('N_delta', 0.0)

        # Dimensionalize if needed
        if not self.dim_flag:
            self._dimensionalize_coefficients(self.rho, self.L, self.U)
        
        # Control and simulation parameters
        self.T_delta = vessel_params['T_delta']

        # Initialize state (symbolic)
        initial_velocity = ca.DM(vessel_params.get('initial_velocity', [0.0]*6))
        initial_position = ca.DM(vessel_params.get('initial_position', [0.0]*6))
        initial_rudder = ca.DM([0.0])
        
        # Combine into state vector
        self.current_state = ca.vertcat(initial_velocity, initial_position, initial_rudder)
        
        # Convert CasADi DM to numpy array properly for history
        self.initial_state = np.array(self.current_state.full()).squeeze()
        
        # Initialize history with proper numpy array
        num_steps = int(self.Tmax / self.dt) + 2
        self.history = np.zeros((num_steps, len(self.initial_state)))
        # Store initial state in history with proper conversion
        self.history[0, :] = self.initial_state  # Now using numpy array
        
        self.time_index = 1
        self.t = 0.0
        self.control_type = vessel_params['control_type']
        self.delta_c = 0.0

        # Create symbolic variables
        self.x_sym = ca.SX.sym('x', 13,1)
        self.delta_c_sym = ca.SX.sym('delta_c') 

        # Initialize current state (numerical)
        
        # Precompute symbolic ODE
        self.xdot_sym = self.vessel_ode(self.x_sym, self.delta_c_sym)

        # Create CasADi integrator
        self.integrator = self.create_integrator(self.xdot_sym, self.x_sym, self.delta_c_sym, self.dt)
        

    # -----------------------------
    # Mass and added mass matrices
    # -----------------------------
    def _dimensionalize_coefficients(self, rho, L, U):
        #====================================================================================
        # TODO: Code this function to dimenionalize non-dimensional hydrodynamic derivatives
        #====================================================================================
        
        # Write your code here

        
        #====================================================================================
        
        """Convert non-dimensional coefficients to dimensional form"""
        # Surge coefficients
        self.X_u *= 0.5 * rho * L**2 * U
        self.X_ud *= 0.5 * rho * L**3
        
        # Sway coefficients 
        self.Y_v *= 0.5 * rho * L**2 * U
        self.Y_vd *= 0.5 * rho * L**3
        self.Y_r *= 0.5 * rho * L**3 * U
        self.Y_rd *= 0.5 * rho * L**4

        # Yaw coefficients
        self.N_v *= 0.5 * rho * L**3 * U
        self.N_vd *= 0.5 * rho * L**4
        self.N_r *= 0.5 * rho * L**4 * U
        self.N_rd *= 0.5 * rho * L**5

        # Rudder coefficients
        self.Y_delta *= 0.5 * rho * L**2 * U**2
        self.N_delta *= 0.5 * rho * L**3 * U**2

    def _generate_mass_matrix(self):
        #=======================================================================================
        # TODO: Code this function to generate the mass matrix and store it in self.mass_matrix
        #=======================================================================================
        self.mass_matrix = np.zeros((6,6))

        # Write your code here
        m = self.mass
        x_G, y_G, z_G = self.cog  
        I_xx, I_yy, I_zz = self.gyration ** 2 * m  

    
        self.mass_matrix = np.array([[m, 0, 0, 0, m * z_G, -m * y_G],
        [0, m, 0, -m * z_G, 0, m * x_G],
        [0, 0, m, m * y_G, -m * x_G, 0],
        [0, -m * z_G, m * y_G, I_xx, 0, 0],
        [m * z_G, 0, -m * x_G, 0, I_yy, 0],
        [-m * y_G, m * x_G, 0, 0, 0, I_zz]])
        


    def added_mass_matrix(self):
        M_A = ca.SX.zeros(6,6)
        M_A[0,0] = -self.hydro['X_ud']
        M_A[1,1] = -self.hydro['Y_vd']
        M_A[1,5] = -self.hydro['Y_rd']
        M_A[5,1] = -self.hydro['N_vd']
        M_A[5,5] = -self.hydro['N_rd']
        return M_A

    # -----------------------------
    # Coriolis forces
    # -----------------------------
    def coriolis_forces(self, M, vel):
        u=vel[0]
        v=vel[1]
        w=vel[2]
        p=vel[3]
        q=vel[4]
        r=vel[5]
        C = ca.SX.zeros(6,6)
        # Only simple diagonal Coriolis terms for illustration
        C[0,1] = -M[2,2]*r; C[0,2] = M[1,1]*q
        F_c = -ca.mtimes(C, vel[0:6])
        return F_c

    # -----------------------------
    # Hydrodynamics
    # -----------------------------
    def hydrodynamic_forces(self, vel):
        u=vel[0]
        v=vel[1]
        w=vel[2]
        p=vel[3]
        q=vel[4]
        r=vel[5]
        F = ca.SX.zeros(6,1)
        F[0] = self.hydro['X_u']*(u - self.params['U'])
        F[1] = self.hydro['Y_v']*v + self.hydro['Y_r']*r
        F[5] = self.hydro['N_v']*v + self.hydro['N_r']*r
        return F

    def control_forces(self, delta):
        tau = ca.SX.zeros(6,1)
        tau[2] = self.hydro['Y_delta']*delta
        tau[5] = self.hydro['N_delta']*delta
        return tau

    # -----------------------------
   
    # -----------------------------
    def vessel_ode(self, state, delta_c):
        """CasADi symbolic vessel ODE"""
        # Extract state components using proper CasADi indexing
        vel = ca.vertcat(
            state[0], state[1], state[2],
            state[3], state[4], state[5]
        )
        
        pos = ca.vertcat(
            state[6], state[7], state[8]
        )
        
        angles = ca.vertcat(
            state[9], state[10], state[11]
        )
        
        delta = state[12]

        # Initialize state derivative vector
        state_dot = ca.SX.zeros(13, 1)

        # Calculate forces and moments
        F_hyd = self.hydrodynamic_forces(vel)
        F_control = self.control_forces(delta)

        # Get mass matrices
        M_RB = self.mass_matrix
        M_A = self.added_mass_matrix()
        M = M_RB + M_A

        # Calculate Coriolis force
        F_coriolis = self.coriolis_forces(M, vel)

        # Sum forces
        F = F_hyd + F_control + F_coriolis

        # Velocity derivatives
        accel = ca.mtimes(ca.inv(M), F)
        for i in range(6):
            state_dot[i] = accel[i]

        # Position derivatives
        J1 = eul_to_rotm(angles)
        pos_dot = ca.mtimes(J1, ca.vertcat(vel[0], vel[1], vel[2]))
        for i in range(3):
            state_dot[i+6] = pos_dot[i]

        # Euler angle derivatives
        J2 = eul_rate_matrix(angles)
        ang_dot = ca.mtimes(J2, ca.vertcat(vel[3], vel[4], vel[5]))
        for i in range(3):
            state_dot[i+9] = ang_dot[i] 

        # Rudder dynamics (first order lag)
        state_dot[12] = (delta_c - delta) / self.T_delta

        return state_dot

    # -----------------------------
    # CasADi integrator (one-step)
    # -----------------------------
    
    
        
    # def create_integrator(self, xdot, x, u, dt):
    #     """
    #     Create an RK4 step as a CasADi Function: xf = RK4(x,u)
    #     xdot is the symbolic rhs (self.xdot_sym) or will be computed by vessel_ode.
    #     """
    #     # Build an ODE evaluator (returns a vector)
    #     f = ca.Function('f', [x, u], [xdot])   # good: f(x,u)[0] is the vector

    #     # RK4 stages (each f(...) returns a 1-element list; take [0])
    #     k1 = f(x, u)[0]
    #     k2 = f(x + (dt/2) * k1, u)[0]
    #     k3 = f(x + (dt/2) * k2, u)[0]
    #     k4 = f(x + dt * k3, u)[0]

    #     # RK4 update
    #     x_next = x + (dt/6) * (k1 + 2*k2 + 2*k3 + k4)

    #     # Return a callable integrator
    #     return ca.Function('rk4_integrator', [x, u], [x_next], ['x0', 'p'], ['xf'])

    # # -----------------------------
    # Step forward
    
    def create_integrator(self, xdot, x, u, dt):
        """Create CasADi integrator with correct options"""
        # Define ODE dictionary
        ode = {
            'x': x,    # State
            'p': u,    # Control parameters
            'ode': xdot # Right hand side of ODE
        }
        
        # Integrator options for CVODES
        opts = {
            'tf': dt,           # Final time
            'abstol': 1e-8,     # Absolute tolerance
            'reltol': 1e-8,     # Relative tolerance
            'max_num_steps': 100,  # Maximum number of steps
            'print_stats': False
        }
        
        # Create and return integrator
        return ca.integrator('integrator', 'cvodes', ode, opts)
        # -----------------------------
    # def step(self, delta_c_val):
    #     """Step forward in time using CasADi integrator"""
    #     # Handle symbolic inputs
    #     if isinstance(self.current_state, (ca.SX, ca.MX)) or isinstance(delta_c_val, (ca.SX, ca.MX)):
    #         # For symbolic computation, just return the integrated state
    #         sol = self.integrator(x0=self.current_state, p=delta_c_val)
    #         return sol['xf']
    #     else:
    #         try:
    #             # For numeric computation
    #             sol = self.integrator(x0=self.current_state, p=delta_c_val)
                
    #             # Convert CasADi DM to numpy safely
    #             if isinstance(sol['xf'], ca.DM):
    #                 self.current_state = np.array(sol['xf'].full()).flatten()
    #             else:
    #                 self.current_state = sol['xf']
                
    #             # Store in history
    #             self.history[self.time_index, :] = self.current_state
    #             self.time_index += 1
    #             self.t += self.dt
                
    #             return self.current_state
                
    #         except Exception as e:
    #             print(f"Error in step method: {e}")
    #             print(f"current_state type: {type(self.current_state)}")
    #             print(f"delta_c_val type: {type(delta_c_val)}")
    #             raise 


    def step(self, delta_c_val):
        """
        Advance one dt. If delta_c_val or current_state is symbolic return symbolic xf.
        If numeric, convert x0/p -> DM, call integrator and convert DM -> numpy.
        """
        # Symbolic path: keep everything symbolic
        if isinstance(delta_c_val, (ca.SX, ca.MX)) or isinstance(self.current_state, (ca.SX, ca.MX)):
            sol = self.integrator(x0=self.current_state, p=delta_c_val)
            # return SX/MX next state (used during MPC construction)
            return sol['xf']

        # Numeric path: convert inputs to DM so integrator returns DM (no implicit SX->numpy)
        x0_dm = ca.DM(self.current_state)        # ensures integrator sees DM
        p_dm = ca.DM(delta_c_val)
        sol = self.integrator(x0=x0_dm, p=p_dm)  # sol['xf'] is DM

        # convert DM to numpy safely
        xf_dm = sol['xf']
        try:
            self.current_state = np.array(xf_dm.full()).flatten()
        except Exception:
            # fallback for 1-D DM
            self.current_state = np.array(xf_dm).flatten()

        # advance time and save history
        self.t += self.dt
        if not getattr(self, "ros_flag", False):
            self.history[self.time_index, :] = self.current_state
            self.time_index += 1

        return self.current_state

    # -----------------------------
    # Reset vessel
    # -----------------------------
    def reset(self):
        self.current_state = self.initial_state.copy()
        self.t = 0.0
        self.time_index = 1
        self.history[:] = 0
        self.history[0, :] = self.current_state

    # -----------------------------
    # Simulate vessel
    # -----------------------------
    def simulate(self):
        """Simulate the vessel"""
        
        self.reset()
        while self.t < self.Tmax:
            self.step()
        
        # Trim history array to actual size
        self.history = self.history[:self.time_index, :]
