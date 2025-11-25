import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from mpl_toolkits.mplot3d import Axes3D

# Use Dark Mode for "Cool" Factor
plt.style.use('dark_background')

# ============================================================================
# SCENARIO CONFIGURATION
# ============================================================================
DT = 0.01
T_MAX = 15.0  # Short, intense engagement

# Target: Fast and pulling Gs
TARGET_START = np.array([3000.0, 3000.0, 2000.0])
TARGET_VELOCITY = 400.0   # ~Mach 1.2
TARGET_HEADING = np.array([-1.0, 0.0, 0.0]) # Flying towards -X

# Missile: Fast launch
MISSILE_START = np.array([0.0, 0.0, 0.0])
MISSILE_SPEED = 900.0     # ~Mach 2.6 (Very fast = Large Turn Radius!)
LAUNCH_ERROR_DEG = 60.0   # Massive error to force a hard turn

# Physics Limits
STD_G_LIMIT = 25.0        # Standard Airframe Limit
TVC_G_LIMIT = 60.0        # Thrust Vectoring Limit (Crazy high)

# ============================================================================
# CLASSES
# ============================================================================

class Target:
    def __init__(self):
        self.pos = TARGET_START.copy()
        self.vel = TARGET_HEADING * TARGET_VELOCITY
        self.acc = np.zeros(3)
        self.traj = [self.pos.copy()]

    def update(self, t):
        # Maneuver: 9G Barrel Roll / Break Turn
        # Create a turning acceleration perpendicular to velocity
        v_norm = self.vel / np.linalg.norm(self.vel)
        up = np.array([0, 0, 1])
        right = np.cross(v_norm, up)
        
        # 7G turn + 2G dive
        turn_force = right * 7.0 * 9.81
        dive_force = np.array([0, 0, -2.0 * 9.81])
        self.acc = turn_force + dive_force
        
        self.vel += self.acc * DT
        self.pos += self.vel * DT
        self.traj.append(self.pos.copy())

class Missile:
    def __init__(self, name, color, use_tvc=False):
        self.name = name
        self.color = color
        self.use_tvc = use_tvc
        self.pos = MISSILE_START.copy()
        
        # Launch with error
        angle = np.deg2rad(LAUNCH_ERROR_DEG)
        # Rotate initial velocity vector by 'angle' around Z axis
        rot = np.array([
            [np.cos(angle), -np.sin(angle), 0],
            [np.sin(angle),  np.cos(angle), 0],
            [0, 0, 1]
        ])
        direction = np.dot(rot, (TARGET_START - MISSILE_START))
        direction = direction / np.linalg.norm(direction)
        
        self.vel = direction * MISSILE_SPEED
        self.traj = [self.pos.copy()]
        self.active = True
        self.status = "TRACKING"
        self.g_history = []
        self.mach_history = []
        self.vc_history = []
        self.los_history = []

    def update(self, t, target_pos, target_vel, target_acc):
        if not self.active: 
            # Pad history to keep lengths consistent if inactive
            self.g_history.append(0)
            self.mach_history.append(0)
            self.vc_history.append(0)
            self.los_history.append(0)
            return

        # Relative Geometry
        R = target_pos - self.pos
        dist = np.linalg.norm(R)
        V_missile = self.vel
        vm_mag = np.linalg.norm(V_missile)
        
        # Intercept?
        if dist < 30.0:
            self.status = "SPLASH"
            self.active = False
            return

        # Guidance: Proportional Navigation
        # Calculate LOS Rate
        V_rel = target_vel - V_missile
        omega = np.cross(R, V_rel) / (dist**2)
        los_rate = np.linalg.norm(omega)
        
        # Closing Velocity
        vc = -np.dot(R, V_rel) / dist
        
        # Mach
        mach = vm_mag / 343.0
        
        # PURE PN Term
        acc_cmd = 4.0 * vm_mag * np.cross(omega, V_missile / vm_mag)
        
        # AUGMENTED PN (APN) - Only for the Hero Missile
        if self.use_tvc:
            # Add lead for target acceleration
            acc_cmd += (4.0 / 2) * target_acc

        # G-Limiting logic
        if self.use_tvc and t < 3.0: 
            # TVC MODE: Allow 60G for first 3 seconds
            limit = TVC_G_LIMIT * 9.81
        else:
            # Standard Aerodynamic Limit
            limit = STD_G_LIMIT * 9.81
            
        acc_mag = np.linalg.norm(acc_cmd)
        if acc_mag > limit:
            acc_cmd = (acc_cmd / acc_mag) * limit
            acc_mag = limit

        # Physics
        self.vel += acc_cmd * DT
        self.pos += self.vel * DT
        self.traj.append(self.pos.copy())
        
        # Store Metrics
        self.g_history.append(acc_mag/9.81)
        self.mach_history.append(mach)
        self.vc_history.append(vc)
        self.los_history.append(los_rate)
        
        # Miss condition (flying away)
        if dist > 6000 or (t > 5 and dist > 4000):
            self.status = "LOST"
            self.active = False

# ============================================================================
# SIMULATION LOOP
# ============================================================================
target = Target()
# 1. The "Ghost" - Fast but dumb (Standard limits)
missile_bad = Missile("Legacy (Mk1)", "gray", use_tvc=False)
# 2. The "Hero" - TVC enabled (High Gs allowed)
missile_good = Missile("Advanced (TVC)", "cyan", use_tvc=True)

times = np.arange(0, T_MAX, DT)

print("Simulating engagement...")
for t in times:
    target.update(t)
    missile_bad.update(t, target.pos, target.vel, target.acc)
    missile_good.update(t, target.pos, target.vel, target.acc)
    
    if not missile_bad.active and not missile_good.active:
        break

# ============================================================================
# VISUALIZATION
# ============================================================================
fig = plt.figure(figsize=(16, 9))
ax = fig.add_subplot(111, projection='3d')

# Initial Zoom
ax.view_init(elev=30, azim=-45)

# Trajectories
t_traj = np.array(target.traj)
m1_traj = np.array(missile_bad.traj)
m2_traj = np.array(missile_good.traj)

# Lines
line_target, = ax.plot([], [], [], color='red', linestyle='--', label='Target (Bandit)')
line_bad, = ax.plot([], [], [], color='white', alpha=0.3, linewidth=1, label='Standard Missile (30G Limit)')
line_good, = ax.plot([], [], [], color='cyan', linewidth=2, label='TVC Missile (60G Limit)')

# Heads
head_target, = ax.plot([], [], [], 'ro', markersize=5)
head_bad, = ax.plot([], [], [], 'wo', markersize=3, alpha=0.3)
head_good, = ax.plot([], [], [], 'c^', markersize=8)

# HUD Text
# Moved to the right side as requested, adjusted for visibility
hud_text = ax.text2D(0.60, 0.90, "", transform=ax.transAxes, 
                     family='monospace', color='lime', fontsize=9)

ax.set_xlim(min(TARGET_START[0], MISSILE_START[0])-1000, max(TARGET_START[0], MISSILE_START[0])+1000)
ax.set_ylim(min(TARGET_START[1], MISSILE_START[1])-1000, max(TARGET_START[1], MISSILE_START[1])+1000)
ax.set_zlim(0, 4000)
ax.set_xlabel("X")
ax.set_ylabel("Y")
ax.set_zlabel("Z")
ax.legend(loc='lower right')
ax.grid(False) # Turn off grid for cleaner look
ax.axis('off') # Turn off axis for full HUD look

# Add a ground plane grid manually
xx, yy = np.meshgrid(np.arange(-5000, 10000, 1000), np.arange(-5000, 10000, 1000))
ax.plot_wireframe(xx, yy, np.zeros_like(xx), color='green', alpha=0.1)

# Calculate Peak Metrics
hero_max_g = max(missile_good.g_history) if missile_good.g_history else 0.0
hero_max_mach = max(missile_good.mach_history) if missile_good.mach_history else 0.0
hero_impact_vel = missile_good.vc_history[-1] if missile_good.vc_history else 0.0

def update(frame):
    # Speed up playback
    i = frame * 5
    if i >= len(times) - 1: i = len(times) - 1
    
    # Update Target
    # Safe indexing for target
    ti = min(i, len(t_traj)-1)
    line_target.set_data(t_traj[:ti, 0], t_traj[:ti, 1])
    line_target.set_3d_properties(t_traj[:ti, 2])
    head_target.set_data([t_traj[ti, 0]], [t_traj[ti, 1]])
    head_target.set_3d_properties([t_traj[ti, 2]])

    # Update Bad Missile
    b_i = min(i, len(m1_traj)-1)
    line_bad.set_data(m1_traj[:b_i, 0], m1_traj[:b_i, 1])
    line_bad.set_3d_properties(m1_traj[:b_i, 2])
    head_bad.set_data([m1_traj[b_i, 0]], [m1_traj[b_i, 1]])
    head_bad.set_3d_properties([m1_traj[b_i, 2]])
    
    # Update Good Missile
    g_i = min(i, len(m2_traj)-1)
    line_good.set_data(m2_traj[:g_i, 0], m2_traj[:g_i, 1])
    line_good.set_3d_properties(m2_traj[:g_i, 2])
    head_good.set_data([m2_traj[g_i, 0]], [m2_traj[g_i, 1]])
    head_good.set_3d_properties([m2_traj[g_i, 2]])
    
    # Dynamic Camera (Follow the Hero)
    mx, my, mz = m2_traj[g_i]
    tx, ty, tz = t_traj[ti]
    mid_x, mid_y, mid_z = (mx+tx)/2, (my+ty)/2, (mz+tz)/2
    
    ax.set_xlim(mid_x - 1500, mid_x + 1500)
    ax.set_ylim(mid_y - 1500, mid_y + 1500)
    ax.set_zlim(mid_z - 1500, mid_z + 1500)
    
    # Telemetry
    dist_bad = np.linalg.norm(m1_traj[b_i] - t_traj[ti])
    dist_good = np.linalg.norm(m2_traj[g_i] - t_traj[ti])
    
    # Safe access to history
    def get_hist(missile, idx, attr):
        hist = getattr(missile, attr)
        return hist[idx] if idx < len(hist) else hist[-1] if len(hist) > 0 else 0
    
    g_load = get_hist(missile_good, g_i, 'g_history')
    mach = get_hist(missile_good, g_i, 'mach_history')
    vc = get_hist(missile_good, g_i, 'vc_history')
    los = get_hist(missile_good, g_i, 'los_history')
    
    stats = (
        f"TIME: {times[i]:.2f} s\n"
        f"----------------------\n"
        f"LEGACY [Mk1]  | DIST: {dist_bad:.0f} m | {missile_bad.status}\n"
        f"MODERN [TVC]  | DIST: {dist_good:.0f} m | {missile_good.status}\n"
        f"----------------------\n"
        f"HERO TELEMETRY\n"
        f"G-LOAD        : {g_load:.1f} G\n"
        f"MACH          : {mach:.2f}\n"
        f"CLOSING VEL   : {vc:.0f} m/s\n"
        f"LOS RATE      : {los:.4f} rad/s\n"
        f"TVC SYSTEM    : {'ACTIVE' if times[i] < 3.0 else 'OFFLINE'}\n"
        f"----------------------\n"
        f"SESSION PEAKS\n"
        f"MAX G-LOAD    : {hero_max_g:.1f} G\n"
        f"MAX MACH      : {hero_max_mach:.2f}\n"
        f"IMPACT VEL    : {hero_impact_vel:.0f} m/s"
    )
    hud_text.set_text(stats)
    
    return line_target, line_bad, line_good

anim = FuncAnimation(fig, update, frames=len(times)//5, interval=30, blit=False)
plt.show()
