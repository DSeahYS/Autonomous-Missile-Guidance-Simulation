import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
from matplotlib.widgets import Button, RadioButtons, Slider
from matplotlib.animation import FuncAnimation
from Simulation import SimulationEnv

class MissileSimApp:
    def __init__(self):
        # Simulation Parameters
        self.dt = 0.05
        self.sim_speed = 1 # 1x, 2x, 4x
        self.missile_init_base = {'pos': [0, 0, 0], 'vel': [300.0, 50.0, 50.0]}
        self.target_init_base = {'pos': [5000, 2000, 1000], 'vel': [-100, 0, 0]}
        
        # Control State
        self.key_states = {
            'i': False, 'k': False, 'j': False, 'l': False, 
            'u': False, 'o': False
        }
        self.is_running = True
        self.sim_env = None
        
        # Disable default Matplotlib keymaps to prevent conflicts
        # s: save, l: yscale, k: xscale (sometimes), etc.
        try:
            plt.rcParams['keymap.save'] = ''
            plt.rcParams['keymap.fullscreen'] = ''
            plt.rcParams['keymap.yscale'] = ''
            plt.rcParams['keymap.xscale'] = ''
        except KeyError:
            pass
        
        # Setup Figure and Layout
        self.fig = plt.figure(figsize=(16, 9))
        self.fig.canvas.manager.set_window_title('Dual Missile Guidance Simulation')
        
        # 3D Plot Area
        self.ax = self.fig.add_axes([0.05, 0.35, 0.6, 0.6], projection='3d')
        
        # Telemetry Graphs
        self.ax_g = self.fig.add_axes([0.05, 0.05, 0.25, 0.2])
        self.ax_los = self.fig.add_axes([0.35, 0.05, 0.25, 0.2])
        
        # Controls Area
        self.ax_controls = self.fig.add_axes([0.7, 0.05, 0.25, 0.9])
        self.ax_controls.axis('off')
        
        # Widgets
        # Maneuver Selection
        self.ax_radio = self.fig.add_axes([0.72, 0.80, 0.15, 0.15])
        self.ax_radio.set_title('Target Maneuver')
        self.radio = RadioButtons(self.ax_radio, ('Constant', 'Sine Wave', 'Circular', 'User Control'))
        self.radio.on_clicked(self.reset_simulation)
        
        # Sim Speed Selection
        self.ax_speed = self.fig.add_axes([0.72, 0.65, 0.15, 0.10])
        self.ax_speed.set_title('Sim Speed')
        self.radio_speed = RadioButtons(self.ax_speed, ('1x', '2x', '4x'))
        self.radio_speed.on_clicked(self.set_speed)
        
        # View Selection
        self.ax_view = self.fig.add_axes([0.72, 0.50, 0.15, 0.12])
        self.ax_view.set_title('Camera View')
        self.radio_view = RadioButtons(self.ax_view, ('Iso', 'Side', 'Front', 'Top'))
        self.radio_view.on_clicked(self.set_view)
        
        # Sliders
        self.ax_slider_m = self.fig.add_axes([0.72, 0.45, 0.2, 0.03])
        self.slider_m = Slider(self.ax_slider_m, 'Missile Speed', 100.0, 1000.0, valinit=300.0)
        self.slider_m.on_changed(self.reset_simulation)
        
        self.ax_slider_t = self.fig.add_axes([0.72, 0.40, 0.2, 0.03])
        self.slider_t = Slider(self.ax_slider_t, 'Target Speed', 0.0, 500.0, valinit=100.0)
        self.slider_t.on_changed(self.reset_simulation)
        
        # Reset Button
        self.ax_reset = self.fig.add_axes([0.72, 0.30, 0.1, 0.05])
        self.btn_reset = Button(self.ax_reset, 'Reset')
        self.btn_reset.on_clicked(self.reset_simulation)
        
        # Telemetry Text
        self.text_telemetry = self.fig.text(0.72, 0.05, '', fontsize=9, fontfamily='monospace', verticalalignment='bottom')
        
        # Plot Elements
        self.t_line, = self.ax.plot([], [], [], label='Target', color='red', linestyle='--')
        self.t_head, = self.ax.plot([], [], [], marker='x', color='red')
        
        self.leg_line, = self.ax.plot([], [], [], label='Legacy (25G, PN)', color='gray', alpha=0.6)
        self.leg_head, = self.ax.plot([], [], [], marker='o', color='gray', markersize=4)
        
        self.mod_line, = self.ax.plot([], [], [], label='Modern (60G, APN)', color='blue', linewidth=2)
        self.mod_head, = self.ax.plot([], [], [], marker='^', color='blue', markersize=6)
        
        # Graph Elements
        self.g_leg_line, = self.ax_g.plot([], [], color='gray', linestyle='--', label='Legacy G')
        self.g_mod_line, = self.ax_g.plot([], [], color='blue', label='Modern G')
        self.ax_g.set_title('G-Load History')
        self.ax_g.set_ylabel('G-Force')
        self.ax_g.set_xlabel('Time (s)')
        self.ax_g.legend(loc='upper right', fontsize='small')
        self.ax_g.grid(True)
        
        self.los_leg_line, = self.ax_los.plot([], [], color='gray', linestyle='--', label='Legacy LOS')
        self.los_mod_line, = self.ax_los.plot([], [], color='blue', label='Modern LOS')
        self.ax_los.set_title('LOS Rate History')
        self.ax_los.set_ylabel('Rad/s')
        self.ax_los.set_xlabel('Time (s)')
        self.ax_los.legend(loc='upper right', fontsize='small')
        self.ax_los.grid(True)
        
        self.ax.set_xlabel('X (m)')
        self.ax.set_ylabel('Y (m)')
        self.ax.set_zlabel('Z (m)')
        self.ax.legend()
        
        # Event Connections
        self.fig.canvas.mpl_connect('key_press_event', self.on_key_press)
        self.fig.canvas.mpl_connect('key_release_event', self.on_key_release)
        
        # Initialize Simulation
        self.reset_simulation(None)
        
        # Start Animation Loop
        self.anim = FuncAnimation(self.fig, self.update, interval=50, blit=False)
        plt.show()

    def set_speed(self, label):
        if label == '1x': self.sim_speed = 1
        elif label == '2x': self.sim_speed = 2
        elif label == '4x': self.sim_speed = 4

    def set_view(self, label):
        if label == 'Iso':
            self.ax.view_init(elev=30, azim=-45)
        elif label == 'Side':
            self.ax.view_init(elev=0, azim=-90)
        elif label == 'Front':
            self.ax.view_init(elev=0, azim=180)
        elif label == 'Top':
            self.ax.view_init(elev=90, azim=-90)
        self.fig.canvas.draw_idle()

    def reset_simulation(self, event):
        selection = self.radio.value_selected
        m_speed = self.slider_m.val
        t_speed = self.slider_t.val
        
        maneuver_type = 'constant'
        maneuver_params = {}
        
        if selection == 'Sine Wave':
            maneuver_type = 'sine'
        elif selection == 'Circular':
            maneuver_type = 'circle'
        elif selection == 'User Control':
            maneuver_type = 'user'
            
        # Update Initial Conditions
        m_vel_base = np.array(self.missile_init_base['vel'])
        m_vel = m_vel_base / np.linalg.norm(m_vel_base) * m_speed
        
        t_vel_base = np.array(self.target_init_base['vel'])
        t_vel = t_vel_base / np.linalg.norm(t_vel_base) * t_speed
        
        missile_init = {'pos': self.missile_init_base['pos'], 'vel': m_vel}
        target_init = {'pos': self.target_init_base['pos'], 'vel': t_vel, 
                       'maneuver_type': maneuver_type, 'maneuver_params': maneuver_params}
        
        self.sim_env = SimulationEnv(missile_init, target_init)
        self.is_running = True
        
        # Reset Plot Limits
        self.ax.set_xlim(-1000, 6000)
        self.ax.set_ylim(-1000, 6000)
        self.ax.set_zlim(0, 3000)
        
        # Clear trails
        self.t_line.set_data([], [])
        self.t_line.set_3d_properties([])
        self.leg_line.set_data([], [])
        self.leg_line.set_3d_properties([])
        self.mod_line.set_data([], [])
        self.mod_line.set_3d_properties([])
        
        # Clear Graphs
        self.g_leg_line.set_data([], [])
        self.g_mod_line.set_data([], [])
        self.los_leg_line.set_data([], [])
        self.los_mod_line.set_data([], [])
        
        self.ax_g.set_xlim(0, 10)
        self.ax_g.set_ylim(0, 15)
        self.ax_los.set_xlim(0, 10)
        self.ax_los.set_ylim(0, 0.1)

    def on_key_press(self, event):
        if event.key in self.key_states:
            self.key_states[event.key] = True

    def on_key_release(self, event):
        if event.key in self.key_states:
            self.key_states[event.key] = False

    def update(self, frame):
        if not self.is_running:
            return
            
        # Execute multiple steps based on speed
        steps = self.sim_speed
        for _ in range(steps):
            if not self.is_running: break
            
            # Handle User Input
            target_accel = None
            if self.radio.value_selected == 'User Control':
                target_accel = np.zeros(3)
                accel_mag = 50.0
                # IJKL for XY Plane
                if self.key_states['i']: target_accel[1] += accel_mag # +Y (Forward)
                if self.key_states['k']: target_accel[1] -= accel_mag # -Y (Backward)
                if self.key_states['j']: target_accel[0] -= accel_mag # -X (Left)
                if self.key_states['l']: target_accel[0] += accel_mag # +X (Right)
                
                # U/O for Z Axis
                if self.key_states['o']: target_accel[2] += accel_mag # +Z (Up)
                if self.key_states['u']: target_accel[2] -= accel_mag # -Z (Down)
            
            done, info = self.sim_env.step(self.dt, target_accel_cmd=target_accel)
            if done:
                self.is_running = False
                print(info)
        
        # Update 3D Plot
        t_pos = np.array(self.sim_env.history['target_pos'])
        leg_pos = np.array(self.sim_env.history['legacy_pos']) if self.sim_env.history['legacy_pos'] else np.empty((0,3))
        mod_pos = np.array(self.sim_env.history['modern_pos']) if self.sim_env.history['modern_pos'] else np.empty((0,3))
        
        trail_len = 50
        
        # Target
        if len(t_pos) > 0:
            self.t_line.set_data(t_pos[-trail_len:, 0], t_pos[-trail_len:, 1])
            self.t_line.set_3d_properties(t_pos[-trail_len:, 2])
            self.t_head.set_data([t_pos[-1, 0]], [t_pos[-1, 1]])
            self.t_head.set_3d_properties([t_pos[-1, 2]])
        
        # Legacy
        if len(leg_pos) > 0:
            self.leg_line.set_data(leg_pos[-trail_len:, 0], leg_pos[-trail_len:, 1])
            self.leg_line.set_3d_properties(leg_pos[-trail_len:, 2])
            self.leg_head.set_data([leg_pos[-1, 0]], [leg_pos[-1, 1]])
            self.leg_head.set_3d_properties([leg_pos[-1, 2]])
            
        # Modern
        if len(mod_pos) > 0:
            self.mod_line.set_data(mod_pos[-trail_len:, 0], mod_pos[-trail_len:, 1])
            self.mod_line.set_3d_properties(mod_pos[-trail_len:, 2])
            self.mod_head.set_data([mod_pos[-1, 0]], [mod_pos[-1, 1]])
            self.mod_head.set_3d_properties([mod_pos[-1, 2]])
        
        # Update Graphs
        time = np.array(self.sim_env.history['time'])
        
        if len(time) > 0:
            # G-Load
            if len(self.sim_env.history['legacy_g']) > 0:
                self.g_leg_line.set_data(time[:len(self.sim_env.history['legacy_g'])], self.sim_env.history['legacy_g'])
            if len(self.sim_env.history['modern_g']) > 0:
                self.g_mod_line.set_data(time[:len(self.sim_env.history['modern_g'])], self.sim_env.history['modern_g'])
                
            # LOS Rate
            if len(self.sim_env.history['legacy_los']) > 0:
                self.los_leg_line.set_data(time[:len(self.sim_env.history['legacy_los'])], self.sim_env.history['legacy_los'])
            if len(self.sim_env.history['modern_los']) > 0:
                self.los_mod_line.set_data(time[:len(self.sim_env.history['modern_los'])], self.sim_env.history['modern_los'])
            
            # Limits
            self.ax_g.set_xlim(0, max(10, time[-1]))
            self.ax_g.set_ylim(0, 70) # Fixed to show 60G limit
            self.ax_los.set_xlim(0, max(10, time[-1]))
            self.ax_los.set_ylim(0, 0.5) # Zoom out a bit
        
        # Telemetry Text
        if len(self.sim_env.history['target_pos']) > 0:
            # Safe access to latest data
            def get_latest(key, default=0.0):
                data = self.sim_env.history[key]
                return data[-1] if len(data) > 0 else default
            
            leg_range = get_latest('legacy_range')
            leg_vc = get_latest('legacy_vc')
            leg_mach = get_latest('legacy_mach')
            leg_g = get_latest('legacy_g')
            leg_los = get_latest('legacy_los')
            leg_status = self.sim_env.legacy_status
            
            mod_range = get_latest('modern_range')
            mod_vc = get_latest('modern_vc')
            mod_mach = get_latest('modern_mach')
            mod_g = get_latest('modern_g')
            mod_los = get_latest('modern_los')
            mod_status = self.sim_env.modern_status
            
            telemetry_str = (
                f"-- DUAL TELEMETRY --\n"
                f"METRIC      | LEGACY (Gray) | MODERN (Blue)\n"
                f"------------|---------------|--------------\n"
                f"STATUS      | {leg_status:13s} | {mod_status}\n"
                f"RANGE (m)   | {leg_range:13.1f} | {mod_range:.1f}\n"
                f"CLOSING m/s | {leg_vc:13.1f} | {mod_vc:.1f}\n"
                f"MACH        | {leg_mach:13.2f} | {mod_mach:.2f}\n"
                f"G-LOAD (G)  | {leg_g:13.1f} | {mod_g:.1f}\n"
                f"LOS (rad/s) | {leg_los:13.4f} | {mod_los:.4f}\n"
                f"LIMIT (G)   | 25.0          | 60.0"
            )
            self.text_telemetry.set_text(telemetry_str)

if __name__ == "__main__":
    app = MissileSimApp()
