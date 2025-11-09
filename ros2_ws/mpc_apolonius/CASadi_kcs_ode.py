import casadi as ca

import yaml
from casadi_class_vessel import Vessel
import numpy as np

def simulation(X0, control, dt, flag=False):
    """
    Simulate the vessel dynamics over time using the Vessel class and parameters from input.yml.
    """
    # Load vessel parameters from input.yml
    with open('input.yml', 'r') as file:
        params = yaml.safe_load(file)
#D:\fuel AI prediction in atonomous mode\sookshma\cooperative pursuer1
    # Extract vessel parameters
    vessel_params = {
        'g':  params['gravity'],
        'rho': params['density'],
        'L': params['length'],
        'U': params['speed'],
        'mass': params['mass'],
        'cog': params['cog'],
        'gyration': params['gyration'],
        'T_delta': params['T_delta'],
        'initial_velocity': X0[:6],  # Use the provided initial state for velocity
        'initial_position': X0[6:12],  # Use the provided initial state for position
        'sim_time': params['sim_time'],
        'time_step': dt,  # Override the time step with the provided dt
        'control_type': params['control_type']
    }

    # Load hydrodynamic coefficients from the specified file
    with open(params['hydrodynamic_coefficients'], 'r') as hyd_file:
        hydrodynamic_data = yaml.safe_load(hyd_file)

    # Initialize the Vessel instanc
      # control may be CasADi SX/MX (MPC) or numpy (runtime). handle both explicitly.
    if isinstance(control, (ca.SX, ca.MX)):
        # symbolic path — keep symbolic degrees -> radians conversion
        n_prop = control[0]
        rudder_deg = control[1]
        rudder_rad = rudder_deg * ca.pi / 180.0    # symbolic deg->rad
    else:
        # numeric path — robust extraction and clipping
        arr = np.asarray(control)
        if arr.ndim == 2:
            n_prop = float(arr[0,0])
            rudder_deg = float(arr[0,1])
        else:
            # (2,) or (,) shapes
            n_prop = float(arr[0])
            rudder_deg = float(arr[1])
        rudder_deg = float(np.clip(rudder_deg, -35.0, 35.0))
        rudder_rad = float(np.deg2rad(rudder_deg))
    vessel = Vessel(vessel_params, hydrodynamic_data) 
    vessel.current_state = X0

  
    print("rudder in casadi kcs ode simulation function (rad):",rudder_rad)
    # Step simulation with symbolic computation
    new_states = vessel.step(rudder_rad)

    return new_states