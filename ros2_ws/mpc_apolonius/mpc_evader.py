import numpy as np
import casadi as cd
import matplotlib.pyplot as plt
from scipy.interpolate import CubicSpline
from casadi_module_kinematics import ssa
from math import sin,cos,sqrt,pi,exp    
from CASadi_kcs_ode import simulation  # Import the MMG3 dynamics




class controller():  
    def __init__(self, time_step, NP, NC, Q, r):
        self.time_step = time_step
        self.P = NP  # Prediction horizon
        self.NC = NC  # Control horizon
        self.Q = Q   # Cost weights
        self.r = r   # Obstacle radius
        self.current_state = None 
        
        
       
        self.opt_var = cd.vertcat(
        cd.SX.sym('n_prop', self.P),    # Propeller commands
        cd.SX.sym('rudder', self.P)     # Rudder commands in degrees
    )
        self.control_variable = cd.reshape(self.opt_var, (self.P, 2))  # Reshape to matrix form
        
        # Split into propeller and rudder components
        self.n_prop_var = self.control_variable[:, 0]
        self.rudder_var = self.control_variable[:, 1]
        # print("\n=== Initialization ===")
        # print(f"opt_var shape: {self.opt_var.shape}")
        # print(f"control_variable shape: {self.control_variable.shape}")
        
    
    def prediction_model(self, states, n_prop_cmd,rudder_cmd, h):
     """
     Predicts ship's future states using MMG3 dynamics
     
     """
     
    
   
     
    
    # Direct extraction of control inputs (assuming CasADi SX type)

     max_rudder_angle=35
   
     
    # Convert rudder command from degrees to radians using CasADi
    #  print("\nMPC Prediction Model:")
    #  print(f"Input rudder command: {rudder_cmd}")
    
    # First limit the rudder command
     rudder_command = cd.fmin(cd.fmax(rudder_cmd, -max_rudder_angle), max_rudder_angle)
    
    # Create control vector
     control = cd.vertcat(n_prop_cmd, rudder_command)
    
    # RK4 integration
     new_states = simulation(states, control, h)
     if isinstance(new_states, (cd.SX, cd.MX)):
        print("Symbolic states returned")
     else:
        print(f"New rudder angle: {np.degrees(new_states[12]):.2f}°")
     
        
    
     return new_states
  
        
        
        
   

    def evader_cost(self, Xe, Xp1, Xp2, Xp3, goal_evader, t, obs_pos):
        """
        Compute cost combining goal-seeking and evasion
        """
        h = t[1] - t[0]
        xinit = Xe.copy()
        prediction = cd.SX(1,13)

        # Weights for different objectives
        w_dist = 5000.0    # Weight for distance from pursuers
        w_align = 150.0     # Weight for heading alignment
        w_goal = 5000.0     # Weight for goal-seeking
        w_rudder = 0.5    # Small penalty on rudder

        # Initialize cost
        total_cost = 0

        # Predict trajectory
        for k in range(self.P):
            # Get controls
            n_prop = self.control_variable[k, 0]
            rudder = self.control_variable[k, 1]
            
            # Predict next state
            newstate = self.prediction_model(xinit, n_prop, rudder, h)
            xinit = newstate
            
            # Extract positions
            x_e = newstate[6]
            y_e = newstate[7]
            psi_e = newstate[11]
            
            # 1. Goal-seeking cost
            dx_goal = goal_evader[0] - x_e
            dy_goal = goal_evader[1] - y_e
            dist_to_goal = cd.sqrt(dx_goal**2 + dy_goal**2)
            goal_heading = cd.atan2(dy_goal, dx_goal)
            goal_heading_error = ssa(goal_heading - psi_e)
            goal_cost = w_goal * (dist_to_goal + 0.5 * goal_heading_error**2)
            
            # 2. Evasion costs
            # Calculate distances to pursuers
            d1 = cd.sqrt((x_e - Xp1[6])**2 + (y_e - Xp1[7])**2)
            d2 = cd.sqrt((x_e - Xp2[6])**2 + (y_e - Xp2[7])**2)
            d3 = cd.sqrt((x_e - Xp3[6])**2 + (y_e - Xp3[7])**2)
            
            # Distance cost - maximize distance to closest pursuer
            min_dist = cd.fmin(d1, cd.fmin(d2, d3))
            dist_cost = w_dist * (1.0/min_dist)
            
            # Calculate optimal escape direction (away from pursuers' center)
            px_avg = (Xp1[6] + Xp2[6] + Xp3[6])/3
            py_avg = (Xp1[7] + Xp2[7] + Xp3[7])/3
            escape_heading = cd.atan2(y_e - py_avg, x_e - px_avg)
            
            # Blend goal and escape headings based on pursuer proximity
            danger = 1.0/(1.0 + min_dist)  # 1 when close, 0 when far
            desired_heading = (1-danger)*goal_heading + danger*escape_heading
            heading_error = ssa(desired_heading - psi_e)
            align_cost = w_align * heading_error**2
            
            # Add all costs
            total_cost += dist_cost + align_cost + goal_cost + w_rudder * rudder**2

        return total_cost
    def nlpsolve_with_cost(self, Xe, Xp1, Xp2, Xp3, goal_evader, t, obs_pos):
        #print("\n=== Starting nlpsolve_with_cost ===")
        
        # Initial guess - Better initialization
        n0 = 1* np.ones(self.P)  # Initial propeller speed at minimum
        u0 = 10*np.ones(self.P)       # Initial rudder angles at zero
        if hasattr(self, 'prev_solution'):
         x0 = self.prev_solution
        else:
         x0 = np.concatenate([n0, u0])  # Default initial guess
        #x0 = np.concatenate([n0, u0])
        #print(f"Initial guess shape: {x0.shape}")
        
        # Bounds
        lbx_prop = [.5] * self.P                    
        ubx_prop = [4] * self.P                  
        lbx_rudder = [-35 ] * self.P    
        ubx_rudder = [35 ] * self.P     
        
        # Combine bounds
        lbx = np.concatenate([lbx_prop, lbx_rudder])
        ubx = np.concatenate([ubx_prop, ubx_rudder])
        #print(f"Bounds shapes - lbx: {lbx.shape}, ubx: {ubx.shape}")
        
        self.g = []
        self.lbg = []
        self.ubg = []
        
       
        f = self.evader_cost(Xe, Xp1, Xp2, Xp3, goal_evader, t, obs_pos)
        #print(f"Cost shape: {f.shape}")
        
        # Convert constraints to vectors
        g = cd.vertcat(*self.g) if self.g else cd.SX.zeros(0, 1)
        lbg = np.array(self.lbg)
        ubg = np.array(self.ubg)
        
        nlp = {
            'x': self.opt_var,  # Use the optimization variable defined in __init__
            'f': f,
            'g': g
        }  
        
        # Set solver options
        opts = {
            'ipopt.print_level': 0,
            'print_time': 0,
            'ipopt.max_iter': 500,
            'ipopt.tol': 1e-4,
            'ipopt.acceptable_tol': 1e-3,
            'ipopt.mu_strategy': 'adaptive',
            'ipopt.hessian_approximation': 'limited-memory',
            'ipopt.mu_strategy':'adaptive',
            'ipopt.warm_start_init_point': 'yes'
        }
        
        
            #print("Creating solver...")
        solver = cd.nlpsol('solver', 'ipopt', nlp, opts)
            #print("Solver created successfully")
            
            #print("Solving NLP...")
        solved = solver(x0=x0, lbx=lbx, ubx=ubx, lbg=lbg, ubg=ubg)
            #print("NLP solved successfully")
            
            # Extract solution
        solution = np.array(solved['x']).flatten()
        self.prev_solution = solution
        n_prop = solution[:self.P]  
        rudder = 35*np.tanh(solution[self.P:])
        control = np.column_stack([n_prop, rudder])
        predicted_states = []
        current_state = Xe.copy()

        control = np.column_stack([n_prop, rudder])
        print("rudder at mpc ________________________evader command:",rudder[0])
         
        for k in range(self.P):
            # Predict next state using MPC solution
            n_prop = control[:k]
            rudder = control[k:]  
            next_state = self.prediction_model(
                current_state,
                n_prop,
                rudder,
                t[1]-t[0]
            )
            predicted_states.append(next_state)
            current_state = next_state.copy()
        
        # Extract positions for visualization
        predicted_path = np.array([[state[6], state[7]] for state in predicted_states])


        return control,predicted_path
