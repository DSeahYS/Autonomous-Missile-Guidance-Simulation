import numpy as np

def proportional_navigation(missile, target, N=4.0, target_accel=None):
    """
    Calculate acceleration command using Proportional Navigation (PN) in 3D.
    a_cmd = N * Omega x V_missile
    If target_accel is provided, uses Augmented PN (APN):
    a_cmd = N * (Omega x V_missile) + (N/2) * a_target
    
    :param missile: Missile object
    :param target: Target object
    :param N: Navigation constant (typically 3-5)
    :param target_accel: np.array [ax, ay, az] (optional)
    :return: np.array, acceleration command vector [ax, ay, az]
    """
    # Relative position and velocity
    R_vec = target.position - missile.position
    V_vec = target.velocity - missile.velocity
    
    R_mag = np.linalg.norm(R_vec)
    if R_mag < 1e-3:
        return np.zeros(3)
        
    # Closing velocity (V_c)
    # V_c = - (R dot V) / |R|
    # Note: In vector PN formulation, we often use the rotation vector Omega directly.
    
    # LOS Rotation Rate Vector (Omega)
    # Omega = (R x V) / (R dot R)
    Omega = np.cross(R_vec, V_vec) / np.dot(R_vec, R_vec)
    
    # Acceleration command (Pure PN)
    # a_cmd = N * (Omega x V_missile)
    # This ensures acceleration is perpendicular to missile velocity.
    accel_cmd = N * np.cross(Omega, missile.velocity)
    
    # Augmented PN (APN)
    if target_accel is not None:
        accel_cmd += (N / 2.0) * target_accel
    
    return accel_cmd
