

https://github.com/user-attachments/assets/67a0754d-ca1c-469b-b476-ad7fed38c9dd

# Predictive Maintenance & Digital Twin Anomaly Detection for 6-DOF Industrial Robots (ROS 2 Jazzy)

An Industrial IoT (IIoT) and **Zero-Downtime (ZDT) Predictive Maintenance** digital twin built natively on **ROS 2 Jazzy (Ubuntu 24.04)**.

## Key Features
- **Multi-Sensor Servo Telemetry (`/robot/joint3_telemetry`):** Real-time monitoring of Servo Motor Current (A), Gearbox Vibration RMS (g), and Thermal Drift (°C).
- **Z-Score Anomaly Engine & RUL Estimation:** Computes a composite **Machine Health Index (%)** and **Remaining Useful Life (RUL)** to trigger early `WARNING` and `CRITICAL` alerts prior to mechanical breakdown.
- **4-Panel Real-Time ZDT Dashboard:** Live telemetry visualization built with `rclpy` and `matplotlib`.

## Author
**Sukrit** | Robotics & Automation Engineering, Kurukshetra, India
