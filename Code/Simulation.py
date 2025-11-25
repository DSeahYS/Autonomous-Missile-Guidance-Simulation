import numpy as np
from Objects import Missile, Target
from Guidance import proportional_navigation

class SimulationEnv:
    def __init__(self, missile_init, target_init):
        # Initialize Target
        self.target = Target(target_init['pos'], target_init['vel'], 
                             target_init.get('maneuver_type', 'constant'),
                             target_init.get('maneuver_params', {}))
        
        # Initialize Missiles
        # Legacy: Standard G-limit (e.g., 20G), Pure PN
        self.missile_legacy = Missile(missile_init['pos'], missile_init['vel'], g_limit=25.0)
        
        # Modern: High G-limit (e.g., 60G), APN
        self.missile_modern = Missile(missile_init['pos'], missile_init['vel'], g_limit=60.0)
        
        self.time = 0.0
        self.history = {
            'time': [],
            'target_pos': [],
            
            # Legacy Data
            'legacy_pos': [],
            'legacy_range': [],
            'legacy_vc': [],
            'legacy_mach': [],
            'legacy_g': [],
            'legacy_cmd_g': [],
            'legacy_los': [],
            
            # Modern Data
            'modern_pos': [],
            'modern_range': [],
            'modern_vc': [],
            'modern_mach': [],
            'modern_g': [],
            'modern_cmd_g': [],
            'modern_los': []
        }
        
        self.legacy_active = True
        self.modern_active = True
        self.legacy_status = "IN FLIGHT"
        self.modern_status = "IN FLIGHT"
        
    def step(self, dt, target_accel_cmd=None):
        """
        Advance simulation by dt.
        """
        # Update Target
        if target_accel_cmd is not None:
            # Override for user control
            self.target.acceleration = target_accel_cmd
            self.target.velocity += target_accel_cmd * dt
            self.target.position += self.target.velocity * dt
            self.target.time_elapsed += dt
        else:
            self.target.update(dt)
            
        # Helper to update missile
        def update_missile(missile, prefix, active, status, use_apn=False):
            if not active:
                return active, status, {}
                
            R_vec = self.target.position - missile.position
            V_vec = self.target.velocity - missile.velocity
            R_mag = np.linalg.norm(R_vec)
            V_missile_mag = np.linalg.norm(missile.velocity)
            
            # Metrics
            if R_mag > 1e-3:
                V_c = -np.dot(R_vec, V_vec) / R_mag
                Omega = np.cross(R_vec, V_vec) / np.dot(R_vec, R_vec)
                los_rate = np.linalg.norm(Omega)
            else:
                V_c = 0.0
                los_rate = 0.0
            
            mach = V_missile_mag / 343.0
            
            # Hit/Miss Logic
            new_status = status
            new_active = active
            
            if R_mag < 5.0:
                new_status = "INTERCEPT"
                new_active = False
            elif R_mag > 20000: # Lost (Increased from 8000)
                new_status = "LOST"
                new_active = False
            elif self.time > 10.0 and V_c < -100.0: # Opening rate high (Relaxed from 5s, -50)
                 new_status = "MISSED"
                 new_active = False
                 
            # Guidance
            t_acc = self.target.acceleration if use_apn else None
            accel_cmd = proportional_navigation(missile, self.target, N=4.0, target_accel=t_acc)
            
            if new_active:
                missile.update(dt, accel_cmd)
                
            metrics = {
                f'{prefix}_pos': missile.position.copy(),
                f'{prefix}_range': R_mag,
                f'{prefix}_vc': V_c,
                f'{prefix}_mach': mach,
                f'{prefix}_g': missile.g_load,
                f'{prefix}_cmd_g': missile.cmd_g,
                f'{prefix}_los': los_rate
            }
            return new_active, new_status, metrics

        # Update both missiles
        self.legacy_active, self.legacy_status, leg_metrics = update_missile(
            self.missile_legacy, 'legacy', self.legacy_active, self.legacy_status, use_apn=False)
            
        self.modern_active, self.modern_status, mod_metrics = update_missile(
            self.missile_modern, 'modern', self.modern_active, self.modern_status, use_apn=True)
            
        # Record History
        self.history['time'].append(self.time)
        self.history['target_pos'].append(self.target.position.copy())
        
        for k, v in leg_metrics.items():
            self.history[k].append(v)
        for k, v in mod_metrics.items():
            self.history[k].append(v)
            
        self.time += dt
        
        done = not (self.legacy_active or self.modern_active)
        info = f"Legacy: {self.legacy_status} | Modern: {self.modern_status}"
        
        return done, info

# Wrapper for backward compatibility (if needed)
def run_simulation(missile_init, target_init):
    env = SimulationEnv(missile_init, target_init)
    dt = 0.01
    t_max = 20.0
    
    while env.time < t_max:
        done, info = env.step(dt)
        if done:
            break
            
    return env.history
