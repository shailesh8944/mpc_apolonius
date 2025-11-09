import numpy as np
import matplotlib.pyplot as plt
import os

def plot_ship_analysis(states, commanded_rudders, commanded_props, name, save_prefix, plots_dir):
    """
    Enhanced analysis plots for ship motion with proper directory handling
    """
    # Create time array
    time = np.arange(len(commanded_rudders)) * 0.1
    states = states[:len(commanded_rudders)]
    
    # Plot 1: Velocity Analysis
    plt.figure(figsize=(12, 8))
    plt.subplot(2, 1, 1)
    plt.plot(time, states[:, 0], 'b-', label='Surge velocity (u)')
    plt.plot(time, states[:, 1], 'r--', label='Sway velocity (v)')
    plt.xlabel('Time (s)')
    plt.ylabel('Velocity (m/s)')
    plt.title(f'{name} - Velocity Analysis')
    plt.grid(True)
    plt.legend()
    
    plt.subplot(2, 1, 2)
    plt.plot(time, states[:, 5], 'g-', label='Yaw rate (r)')
    plt.xlabel('Time (s)')
    plt.ylabel('Yaw rate (rad/s)')
    plt.grid(True)
    plt.legend()
    plt.tight_layout()
    plt.savefig(os.path.join(plots_dir, f'{save_prefix}_velocity_analysis.png'))
    plt.close()
    
    # Plot 2: Control Inputs
    plt.figure(figsize=(12, 8))
    plt.subplot(2, 1, 1)
    plt.plot(time, commanded_props, 'b-', label='Commanded Propeller')
    plt.plot(time, states[:, 7], 'r--', label='Actual Propeller')
    plt.xlabel('Time (s)')
    plt.ylabel('Propeller RPM')
    plt.title(f'{name} - Propeller Analysis')
    plt.grid(True)
    plt.legend()
    
    plt.subplot(2, 1, 2)
    plt.plot(time, commanded_rudders, 'b-', label='Commanded Rudder')
    m=states[:, 12]*180/np.pi  # Convert radians to degrees
    plt.plot(time, m, 'r--', label='Actual Rudder')
    plt.xlabel('Time (s)')
    plt.ylabel('Rudder Angle (deg)')  # Changed to degrees for better readability
    plt.grid(True)
    plt.legend()
    plt.tight_layout()
    plt.savefig(os.path.join(plots_dir, f'{save_prefix}_control_analysis.png'))
    plt.close()
    
    # Plot 3: Position and Trajectory
    plt.figure(figsize=(10, 10))
    plt.plot(states[:, 6], states[:, 7], 'b-', label='Trajectory')
    plt.plot(states[0, 6], states[0, 7], 'go', label='Start')
    plt.plot(states[-1, 6], states[-1, 7], 'ro', label='End')
    plt.xlabel('X Position (m)')
    plt.ylabel('Y Position (m)')
    plt.title(f'{name} - Trajectory')
    plt.grid(True)
    plt.legend()
    plt.axis('equal')
    plt.savefig(os.path.join(plots_dir, f'{save_prefix}_trajectory.png'))
    plt.close()
    
    # Print analysis information
    print(f"\n=== {name} Analysis ===")
    print(f"Initial position: ({states[0, 6]:.1f}, {states[0, 7]:.1f})")
    print(f"Final position: ({states[-1, 6]:.1f}, {states[-1, 7]:.1f})")
    print(f"Average velocity: {np.mean(np.sqrt(states[:, 0]**2 + states[:, 1]**2)):.2f} m/s")
    print(f"Average propeller: {np.mean(commanded_props):.1f} RPM")
    print(f"Distance traveled: {np.sum(np.sqrt(np.diff(states[:, 6])**2 + np.diff(states[:, 7])**2)):.2f} m")

def generate_analysis_plots(states_pursuer1, states_pursuer2, states_pursuer3, 
                          states_evader, commanded_rudders_p1, commanded_rudders_p2,
                          commanded_rudders_p3, commanded_rudders_e,
                          commanded_props_p1, commanded_props_p2,
                          commanded_props_p3, commanded_props_e, plots_dir="plots"):
    """Generate and save all analysis plots in the specified directory"""
    
    # Ensure plots directory exists
    os.makedirs(plots_dir, exist_ok=True)
    print(f"\nSaving plots to: {plots_dir}")
    
    # Combined trajectory plot
    plt.figure(figsize=(12, 10))
    plt.plot(states_pursuer1[:, 6], states_pursuer1[:, 7], 'b-', label='Pursuer 1')
    plt.plot(states_pursuer2[:, 6], states_pursuer2[:, 7], 'g-', label='Pursuer 2')
    plt.plot(states_pursuer3[:, 6], states_pursuer3[:, 7], 'r-', label='Pursuer 3')
    plt.plot(states_evader[:, 6], states_evader[:, 7], 'k-', label='Evader')
    
    # Add start positions
    plt.plot(states_pursuer1[0, 6], states_pursuer1[0, 7], 'bo', label='P1 Start')
    plt.plot(states_pursuer2[0, 6], states_pursuer2[0, 7], 'go', label='P2 Start')
    plt.plot(states_pursuer3[0, 6], states_pursuer3[0, 7], 'ro', label='P3 Start')
    plt.plot(states_evader[0, 6], states_evader[0, 7], 'ko', label='E Start')
    
    plt.xlabel('X Position (m)')
    plt.ylabel('Y Position (m)')
    plt.title('Combined Trajectories')
    plt.grid(True)
    plt.legend()
    plt.axis('equal')
    plt.savefig(os.path.join(plots_dir, 'combined_trajectories.png'))
    plt.close()
    
    # Individual analysis plots
    states_list = [states_pursuer1, states_pursuer2, states_pursuer3, states_evader]
    rudders_list = [commanded_rudders_p1, commanded_rudders_p2, 
                    commanded_rudders_p3, commanded_rudders_e]
    props_list = [commanded_props_p1, commanded_props_p2, 
                  commanded_props_p3, commanded_props_e]
    names = ['Pursuer 1', 'Pursuer 2', 'Pursuer 3', 'Evader']
    prefixes = ['pursuer1', 'pursuer2', 'pursuer3', 'evader']
    
    for states, rudders, props, name, prefix in zip(states_list, rudders_list, 
                                                   props_list, names, prefixes):
        states = np.array(states)
        rudders = np.array(rudders)
        props = np.array(props)
        
        print(f"\nGenerating plots for {name}")
        plot_ship_analysis(states, rudders, props, name, prefix, plots_dir)