import math
import random
from collections import deque
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as animation
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, String

class RobotPredictiveMaintenanceNode(Node):
    def __init__(self):
        super().__init__('robot_pdm_monitor')
        self.telemetry_pub = self.create_publisher(Float32MultiArray, '/robot/joint3_telemetry', 10)
        self.alert_pub = self.create_publisher(String, '/robot/pdm_status', 10)

        self.window_size = 80
        self.time_hist = deque(maxlen=self.window_size)
        self.current_hist = deque(maxlen=self.window_size)
        self.vib_hist = deque(maxlen=self.window_size)
        self.temp_hist = deque(maxlen=self.window_size)
        self.health_hist = deque(maxlen=self.window_size)

        # Baseline normal operating parameters for Joint-3 Servo Gearbox
        self.base_current = 4.2   # Amperes
        self.base_vib = 0.18      # g RMS
        self.base_temp = 41.0     # Celsius

        self.t = 0.0
        self.dt = 0.25  # 4 Hz live telemetry
        self.status_text = "HEALTHY (NORMAL OPERATION)"
        self.status_color = "#00c853"

        self.timer = self.create_timer(self.dt, self.sample_telemetry)
        self.get_logger().info("Industrial Robot Digital Twin PdM Node Started!")

    def sample_telemetry(self):
        self.t += self.dt
        cycle_t = self.t % 30.0  # 30-second repeating industrial degradation cycle

        # Simulate progressive gearbox wear between t=12s and t=25s
        if cycle_t < 12.0:
            wear_factor = 0.0
        elif cycle_t < 25.0:
            wear_factor = (cycle_t - 12.0) / 13.0
        else:
            wear_factor = 0.0  # Maintenance reset

        # Generate sensor signals with realistic noise
        load_wave = 0.4 * math.sin(2.0 * math.pi * 0.25 * self.t)
        current = self.base_current + load_wave + (2.6 * wear_factor) + random.gauss(0, 0.08)
        vib = self.base_vib + (0.65 * (wear_factor ** 1.4)) + random.gauss(0, 0.015)
        temp = self.base_temp + (18.5 * wear_factor) + random.gauss(0, 0.2)

        # Z-Score Anomaly Index calculation
        z_curr = max(0.0, (current - self.base_current) / 0.45)
        z_vib = max(0.0, (vib - self.base_vib) / 0.06)
        z_temp = max(0.0, (temp - self.base_temp) / 2.5)
        anomaly_score = 0.4 * z_curr + 0.4 * z_vib + 0.2 * z_temp
        health_index = max(5.0, min(100.0, 100.0 - anomaly_score * 11.5))

        if health_index > 75.0:
            self.status_text = f"HEALTHY | RUL: >1200 hrs | Health: {health_index:.1f}%"
            self.status_color = "#00c853"
        elif health_index > 45.0:
            self.status_text = f"WARNING: Bearing Wear Detected | RUL: ~180 hrs | Health: {health_index:.1f}%"
            self.status_color = "#ffab00"
        else:
            self.status_text = f"CRITICAL ALERT: Schedule Joint-3 Maintenance! | Health: {health_index:.1f}%"
            self.status_color = "#ff1744"

        self.time_hist.append(self.t)
        self.current_hist.append(current)
        self.vib_hist.append(vib)
        self.temp_hist.append(temp)
        self.health_hist.append(health_index)

        msg = Float32MultiArray()
        msg.data = [float(current), float(vib), float(temp), float(health_index)]
        self.telemetry_pub.publish(msg)

        s_msg = String()
        s_msg.data = self.status_text
        self.alert_pub.publish(s_msg)

def main():
    rclpy.init()
    node = RobotPredictiveMaintenanceNode()

    plt.style.use('dark_background')
    fig, axs = plt.subplots(2, 2, figsize=(11, 6.5))
    fig.canvas.manager.set_window_title("FANUC-Class ZDT Digital Twin - Predictive Maintenance (ROS 2 Jazzy)")

    def update_plot(frame):
        rclpy.spin_once(node, timeout_sec=0.01)
        if len(node.time_hist) < 2:
            return

        t_arr = list(node.time_hist)
        for ax in axs.flat:
            ax.clear()

        fig.suptitle(f"6-DOF Industrial Robot Digital Twin — {node.status_text}",
                     fontsize=11, fontweight='bold', color=node.status_color)

        # 1. Servo Motor Current
        axs[0, 0].plot(t_arr, list(node.current_hist), color='#29b6f6', linewidth=2)
        axs[0, 0].axhline(5.5, color='#ff5252', linestyle='--', label='Threshold (5.5A)')
        axs[0, 0].set_title("Joint-3 Servo Current (Amperes)")
        axs[0, 0].set_ylabel("Current (A)")
        axs[0, 0].legend(loc='upper left', fontsize=8)
        axs[0, 0].grid(True, alpha=0.2)

        # 2. Gearbox Vibration RMS
        axs[0, 1].plot(t_arr, list(node.vib_hist), color='#ab47bc', linewidth=2)
        axs[0, 1].axhline(0.45, color='#ff5252', linestyle='--', label='ISO Vibration Limit (0.45g)')
        axs[0, 1].set_title("Gearbox Vibration RMS (g)")
        axs[0, 1].set_ylabel("Vibration (g)")
        axs[0, 1].legend(loc='upper left', fontsize=8)
        axs[0, 1].grid(True, alpha=0.2)

        # 3. Gearbox Temperature
        axs[1, 0].plot(t_arr, list(node.temp_hist), color='#ffa726', linewidth=2)
        axs[1, 0].axhline(52.0, color='#ff5252', linestyle='--', label='Thermal Limit (52°C)')
        axs[1, 0].set_title("Servo Gearbox Temperature (°C)")
        axs[1, 0].set_xlabel("Time (s)")
        axs[1, 0].set_ylabel("Temp (°C)")
        axs[1, 0].legend(loc='upper left', fontsize=8)
        axs[1, 0].grid(True, alpha=0.2)

        # 4. Overall Machine Health Index (%)
        axs[1, 1].plot(t_arr, list(node.health_hist), color=node.status_color, linewidth=2.5)
        axs[1, 1].axhline(75.0, color='#ffab00', linestyle=':', label='Warning (75%)')
        axs[1, 1].axhline(45.0, color='#ff1744', linestyle='--', label='Critical (45%)')
        axs[1, 1].set_ylim(0, 105)
        axs[1, 1].set_title("Predictive Health Index & RUL (%)")
        axs[1, 1].set_xlabel("Time (s)")
        axs[1, 1].set_ylabel("Health (%)")
        axs[1, 1].legend(loc='lower left', fontsize=8)
        axs[1, 1].grid(True, alpha=0.2)

        plt.tight_layout(rect=[0, 0.02, 1, 0.93])

    ani = animation.FuncAnimation(fig, update_plot, interval=250, cache_frame_data=False)
    plt.show()

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
