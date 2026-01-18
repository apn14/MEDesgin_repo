import math

import matplotlib.pyplot as plt
import numpy as np
import serial

PORT = "COM3"  # Update to your Nano Every port
BAUD_RATE = 115200

AXIS_LENGTH = 0.8
GYRO_LENGTH = 0.8

fig = plt.figure(figsize=(7, 7))
ax = fig.add_subplot(111, projection="3d")
ax.set_title("BNO055 Orientation + Gyro Vector")
ax.set_xlabel("X")
ax.set_ylabel("Y")
ax.set_zlabel("Z")
ax.set_xlim([-1, 1])
ax.set_ylim([-1, 1])
ax.set_zlim([-1, 1])
ax.grid(True)

line_x, = ax.plot([0, AXIS_LENGTH], [0, 0], [0, 0], color="r", label="X axis")
line_y, = ax.plot([0, 0], [0, AXIS_LENGTH], [0, 0], color="g", label="Y axis")
line_z, = ax.plot([0, 0], [0, 0], [0, AXIS_LENGTH], color="b", label="Z axis")
line_gyro, = ax.plot([0, 0], [0, 0], [0, 0], color="k", label="Gyro")
ax.legend(loc="upper left")

plt.ion()
plt.show()

ser = serial.Serial(PORT, BAUD_RATE, timeout=1)

def rotation_matrix(heading_deg, roll_deg, pitch_deg):
  yaw = math.radians(heading_deg)
  roll = math.radians(roll_deg)
  pitch = math.radians(pitch_deg)

  cz = math.cos(yaw)
  sz = math.sin(yaw)
  cx = math.cos(roll)
  sx = math.sin(roll)
  cy = math.cos(pitch)
  sy = math.sin(pitch)

  r_z = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
  r_y = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
  r_x = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])

  return r_z @ r_y @ r_x

def update_plot(gx, gy, gz, heading, roll, pitch):
  rot = rotation_matrix(heading, roll, pitch)
  x_axis = rot @ np.array([AXIS_LENGTH, 0, 0])
  y_axis = rot @ np.array([0, AXIS_LENGTH, 0])
  z_axis = rot @ np.array([0, 0, AXIS_LENGTH])

  line_x.set_data([0, x_axis[0]], [0, x_axis[1]])
  line_x.set_3d_properties([0, x_axis[2]])
  line_y.set_data([0, y_axis[0]], [0, y_axis[1]])
  line_y.set_3d_properties([0, y_axis[2]])
  line_z.set_data([0, z_axis[0]], [0, z_axis[1]])
  line_z.set_3d_properties([0, z_axis[2]])

  gyro_vec = np.array([gx, gy, gz])
  norm = np.linalg.norm(gyro_vec)
  if norm > 0:
    gyro_vec = gyro_vec / norm * GYRO_LENGTH
  else:
    gyro_vec = np.array([0.0, 0.0, 0.0])

  line_gyro.set_data([0, gyro_vec[0]], [0, gyro_vec[1]])
  line_gyro.set_3d_properties([0, gyro_vec[2]])

  plt.pause(0.001)

try:
  while True:
    line = ser.readline().decode("utf-8", errors="ignore").strip()
    if not line:
      continue
    parts = line.split(",")
    if len(parts) != 6:
      continue

    try:
      gx, gy, gz, hd, rl, pt = map(float, parts)
    except ValueError:
      continue

    update_plot(gx, gy, gz, hd, rl, pt)

except KeyboardInterrupt:
  print("Exiting...")
finally:
  ser.close()
  plt.ioff()
  plt.show()
