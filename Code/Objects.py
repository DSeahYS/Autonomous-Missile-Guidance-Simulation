import numpy as np

class Target:
    def __init__(self, position, velocity, maneuver_type='constant', maneuver_params=None):
        """
        Initialize the Target.
        :param position: list or np.array [x, y, z]
        :param velocity: list or np.array [vx, vy, vz]
        :param maneuver_type: str, 'constant', 'sine', 'circle'
        :param maneuver_params: dict, parameters for the maneuver
        """
        self.position = np.array(position, dtype=float)
        self.velocity = np.array(velocity, dtype=float)
        self.maneuver_type = maneuver_type
        self.params = maneuver_params if maneuver_params else {}
        self.time_elapsed = 0.0
        self.acceleration = np.zeros(3)

    def update(self, dt):
        """
        Update target state.
        :param dt: Time step
        """
        accel = np.zeros(3)
        
        if self.maneuver_type == 'sine':
            # Sinusoidal acceleration in Y axis
            # a_y = A * sin(omega * t)
            amp = self.params.get('amplitude', 50.0) # m/s^2
            freq = self.params.get('frequency', 0.5) # Hz
            omega = 2 * np.pi * freq
            accel[1] = amp * np.sin(omega * self.time_elapsed)
            
        elif self.maneuver_type == 'circle':
            # Constant turn rate in XY plane
            # a = v x omega
            # Simple implementation: constant acceleration perpendicular to velocity
            turn_g = self.params.get('g_load', 3.0) # g's
            g = 9.81
            accel_mag = turn_g * g
            
            # Vector perpendicular to velocity in XY plane: [-vy, vx, 0]
            perp_vec = np.array([-self.velocity[1], self.velocity[0], 0.0])
            norm = np.linalg.norm(perp_vec)
            if norm > 1e-3:
                accel = perp_vec / norm * accel_mag
        
        self.acceleration = accel
        
        # Update velocity
        self.velocity += accel * dt
        
        # Update position
        self.position += self.velocity * dt
        self.time_elapsed += dt

class Missile:
    def __init__(self, position, velocity, g_limit=30.0):
        """
        Initialize the Missile.
        :param position: list or np.array [x, y, z]
        :param velocity: list or np.array [vx, vy, vz]
        :param g_limit: float, max G-load (default 30.0)
        """
        self.position = np.array(position, dtype=float)
        self.velocity = np.array(velocity, dtype=float)
        self.speed = np.linalg.norm(self.velocity)
        self.accel_limit = g_limit * 9.81 # Convert G to m/s^2
        self.g_load = 0.0
        self.g_limit = g_limit
        self.cmd_g = 0.0

    def update(self, dt, accel_cmd):
        """
        Update missile state based on acceleration command.
        :param dt: Time step
        :param accel_cmd: Acceleration vector [ax, ay, az]
        """
        # Limit acceleration magnitude
        accel_mag = np.linalg.norm(accel_cmd)
        self.cmd_g = accel_mag / 9.81
        
        if accel_mag > self.accel_limit:
            accel_cmd = accel_cmd * (self.accel_limit / accel_mag)
            
        self.g_load = np.linalg.norm(accel_cmd) / 9.81

        # Update velocity
        self.velocity += accel_cmd * dt
        
        # Maintain constant speed (energy conservation assumption for simple guidance sim)
        # Or let it vary? Standard PN usually assumes constant speed or thrust=drag.
        # Let's re-normalize to initial speed to keep it simple and stable.
        current_speed = np.linalg.norm(self.velocity)
        if current_speed > 0:
            self.velocity = self.velocity / current_speed * self.speed
        
        # Update position
        self.position += self.velocity * dt
