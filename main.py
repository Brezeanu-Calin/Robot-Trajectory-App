import tkinter as tk
import math
import serial
import time

# Configuration
BLUETOOTH_PORT = 'COM4' 
BAUD_RATE = 9600
CANVAS_SIZE = 500 
PIXELS_TO_MM = 10.0 # 500 pixels * 10 mm = 5000 mm (5 meters)
DEFAULT_PWM = 70 
RDP_TOLERANCE = 10.0 

# Calibration constants for real-time arrow animation (adjust to match physical robot speed)
SIM_LINEAR_SPEED_PX_PER_SEC = 45.0   # Pixels per second at DEFAULT_PWM
SIM_ANGULAR_SPEED_DEG_PER_SEC = 90.0 # Degrees per second at DEFAULT_PWM
ANIM_INTERVAL_MS = 30                # ~33 FPS

def point_line_distance(p, p1, p2):
    x0, y0 = p
    x1, y1 = p1
    x2, y2 = p2
    num = abs((x2 - x1) * (y1 - y0) - (x1 - x0) * (y2 - y1))
    den = math.hypot(x2 - x1, y2 - y1)
    if den == 0: return math.hypot(x0 - x1, y0 - y1)
    return num / den

def rdp(points, epsilon):
    if len(points) < 3:
        return points
    
    dmax = 0
    index = 0
    end = len(points) - 1
    
    for i in range(1, end):
        d = point_line_distance(points[i], points[0], points[end])
        if d > dmax:
            index = i
            dmax = d
            
    if dmax > epsilon:
        rec1 = rdp(points[:index+1], epsilon)
        rec2 = rdp(points[index:], epsilon)
        return rec1[:-1] + rec2
    else:
        return [points[0], points[end]]

class TrajectoryApp:
    def __init__(self, root):
        self.root = root
        self.root.title("Robot Trajectory Controller - 5x5m Area")
        self.root.configure(bg="#f4f4f9")
        
        # --- Top Info Bar ---
        info_frame = tk.Frame(root, bg="#f4f4f9")
        info_frame.pack(pady=10, fill=tk.X)
        
        self.status_label = tk.Label(info_frame, text="Status: Disconnected", fg="red", font=("Arial", 10, "bold"), bg="#f4f4f9")
        self.status_label.pack(side=tk.LEFT, padx=20)
        
        self.distance_label = tk.Label(info_frame, text="Distance: 0.00 m", fg="#333", font=("Arial", 12, "bold"), bg="#f4f4f9")
        self.distance_label.pack(side=tk.RIGHT, padx=20)

        # --- Canvas Area ---
        self.canvas = tk.Canvas(root, width=CANVAS_SIZE, height=CANVAS_SIZE, bg="white", cursor="cross", highlightbackground="#ccc", highlightthickness=2)
        self.canvas.pack(pady=5)
        
        # --- Control Buttons ---
        btn_frame = tk.Frame(root, bg="#f4f4f9")
        btn_frame.pack(pady=10)
        tk.Button(btn_frame, text="Send Trajectory", command=self.send_trajectory, bg="#4CAF50", fg="white", font=("Arial", 10, "bold"), width=15).pack(side=tk.LEFT, padx=10)
        tk.Button(btn_frame, text="Clear Canvas", command=self.clear_canvas, bg="#2196F3", fg="white", font=("Arial", 10, "bold"), width=15).pack(side=tk.LEFT, padx=10)
        tk.Button(btn_frame, text="STOP", command=self.stop_robot, bg="#f44336", fg="white", font=("Arial", 10, "bold"), width=15).pack(side=tk.LEFT, padx=10)
        
        self.points = []
        self.total_distance_mm = 0.0
        
        # Animation state
        self.anim_after_id = None
        self.anim_steps = []
        self.anim_step_idx = 0
        self.anim_elapsed_sec = 0.0
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_heading_deg = 0.0
        
        self.draw_grid()
        self.canvas.bind("<B1-Motion>", self.paint)
        
        # --- Serial Connection ---
        try:
            self.robot_serial = serial.Serial(BLUETOOTH_PORT, BAUD_RATE, timeout=1)
            self.status_label.config(text=f"Status: Connected ({BLUETOOTH_PORT})", fg="green")
        except serial.SerialException:
            self.status_label.config(text=f"Status: Offline ({BLUETOOTH_PORT})", fg="red")
            self.robot_serial = None

    def draw_grid(self):
        """Draws a 5x5 meter grid. 50 pixels = 0.5 meters (500mm)."""
        step = 50
        for i in range(0, CANVAS_SIZE, step):
            self.canvas.create_line(i, 0, i, CANVAS_SIZE, fill="#e8e8e8", tags="grid")
            self.canvas.create_line(0, i, CANVAS_SIZE, i, fill="#e8e8e8", tags="grid")

    def draw_robot_arrow(self, x, y, heading_rad):
        """Draws a green arrow representing the robot's orientation."""
        self.canvas.delete("robot")
        size = 18 
        p1 = (x + size * math.cos(heading_rad), y + size * math.sin(heading_rad))
        p2 = (x + size * math.cos(heading_rad + 2.5), y + size * math.sin(heading_rad + 2.5))
        p3 = (x + size * math.cos(heading_rad - 2.5), y + size * math.sin(heading_rad - 2.5))
        
        self.canvas.create_polygon(p1[0], p1[1], p2[0], p2[1], p3[0], p3[1], fill="#00C853", outline="#00796B", tags="robot", width=2)

    def paint(self, event):
        x, y = event.x, event.y
        
        if self.points:
            last_p = self.points[-1]
            dx, dy = x - last_p[0], y - last_p[1]
            segment_dist = math.hypot(dx, dy) * PIXELS_TO_MM
            self.total_distance_mm += segment_dist
            self.distance_label.config(text=f"Distance: {self.total_distance_mm / 1000:.2f} m")
            
        self.points.append((x, y))
        self.canvas.create_oval(x-2, y-2, x+2, y+2, fill="#333", outline="#333", tags="path")

    def cancel_animation(self):
        if self.anim_after_id is not None:
            self.root.after_cancel(self.anim_after_id)
            self.anim_after_id = None

    def clear_canvas(self):
        self.cancel_animation()
        self.canvas.delete("path", "robot", "simplified")
        self.points = []
        self.total_distance_mm = 0.0
        self.distance_label.config(text="Distance: 0.00 m")

    def stop_robot(self):
        self.cancel_animation()
        self._send_raw_command("STOP")
        print("EMERGENCY STOP SENT")

    def _send_raw_command(self, cmd):
        if self.robot_serial and self.robot_serial.is_open:
            command_string = f"{cmd}\r\n"
            self.robot_serial.write(command_string.encode('ascii'))
            
            response = self.robot_serial.readline().decode('ascii', errors='ignore').strip()
            if response:
                print(f"Robot: {response}")
            time.sleep(0.1)

    def _animate_step(self):
        if self.anim_step_idx >= len(self.anim_steps):
            self.anim_after_id = None
            return

        step = self.anim_steps[self.anim_step_idx]
        dt = ANIM_INTERVAL_MS / 1000.0
        self.anim_elapsed_sec += dt
        duration = step["duration"]
        progress = min(1.0, self.anim_elapsed_sec / duration) if duration > 0 else 1.0

        if step["type"] == "rotate":
            cur_deg = step["start_deg"] + (step["end_deg"] - step["start_deg"]) * progress
            self.robot_heading_deg = cur_deg
            self.draw_robot_arrow(self.robot_x, self.robot_y, math.radians(cur_deg))
        elif step["type"] == "move":
            cur_x = step["start_x"] + (step["end_x"] - step["start_x"]) * progress
            cur_y = step["start_y"] + (step["end_y"] - step["start_y"]) * progress
            self.robot_x, self.robot_y = cur_x, cur_y
            self.draw_robot_arrow(cur_x, cur_y, math.radians(self.robot_heading_deg))

        if progress >= 1.0:
            self.anim_step_idx += 1
            self.anim_elapsed_sec = 0.0

        self.anim_after_id = self.root.after(ANIM_INTERVAL_MS, self._animate_step)

    def send_trajectory(self):
        if len(self.points) < 2: 
            return
            
        self.cancel_animation()
        self.canvas.delete("simplified", "robot")
        simplified_points = rdp(self.points, RDP_TOLERANCE)
        
        for i in range(len(simplified_points) - 1):
            p1 = simplified_points[i]
            p2 = simplified_points[i+1]
            self.canvas.create_line(p1[0], p1[1], p2[0], p2[1], fill="#FF5252", width=3, tags="simplified")
            
        commands = []
        self.anim_steps = []
        current_heading = 0.0 

        for i in range(len(simplified_points) - 1):
            p1 = simplified_points[i]
            p2 = simplified_points[i + 1]
            
            dx = p2[0] - p1[0]
            dy = p2[1] - p1[1]
            
            target_heading = math.degrees(math.atan2(dy, dx))
            turn_angle = (target_heading - current_heading + 180) % 360 - 180
            
            if turn_angle > 5:
                commands.append(f"RRA,{int(abs(turn_angle))},{DEFAULT_PWM}")
                self.anim_steps.append({
                    "type": "rotate",
                    "start_deg": current_heading,
                    "end_deg": current_heading + turn_angle,
                    "duration": abs(turn_angle) / SIM_ANGULAR_SPEED_DEG_PER_SEC
                })
            elif turn_angle < -5:
                commands.append(f"RLA,{int(abs(turn_angle))},{DEFAULT_PWM}")
                self.anim_steps.append({
                    "type": "rotate",
                    "start_deg": current_heading,
                    "end_deg": current_heading + turn_angle,
                    "duration": abs(turn_angle) / SIM_ANGULAR_SPEED_DEG_PER_SEC
                })
                
            current_heading = target_heading
            
            dist_px = math.hypot(dx, dy)
            distance_mm = int(dist_px * PIXELS_TO_MM)
            if distance_mm > 0:
                distance_cm = distance_mm // 10
                commands.append(f"MFD,{distance_cm},{DEFAULT_PWM}")
                self.anim_steps.append({
                    "type": "move",
                    "start_x": p1[0],
                    "start_y": p1[1],
                    "end_x": p2[0],
                    "end_y": p2[1],
                    "duration": dist_px / SIM_LINEAR_SPEED_PX_PER_SEC
                })

        chunk_size = 10
        for i in range(0, len(commands), chunk_size):
            chunk = commands[i:i + chunk_size]
            
            self._send_raw_command("BEGIN")
            for cmd in chunk:
                print(f"Sending: {cmd}")
                self._send_raw_command(cmd)
            self._send_raw_command("END")
            self._send_raw_command("RUN")
            
            if i + chunk_size < len(commands):
                time.sleep(len(chunk) * 1.5) 

        # Place green arrow at the start point and begin live playback
        self.robot_x, self.robot_y = simplified_points[0]
        self.robot_heading_deg = 0.0
        self.draw_robot_arrow(self.robot_x, self.robot_y, 0.0)
        self.anim_step_idx = 0
        self.anim_elapsed_sec = 0.0
        self._animate_step()
                
        print("All trajectories sent.")

if __name__ == "__main__":
    root = tk.Tk()
    app = TrajectoryApp(root)
    root.mainloop()