import random
from math import cos, pi, radians, sin

from pybricks.ev3devices import GyroSensor, Motor, UltrasonicSensor
from pybricks.hubs import EV3Brick
from pybricks.parameters import Port
from pybricks.tools import wait

# --- Constants ---
  # Raw constants
DETECTION_DISTANCE = 1500  # Millimeters
DISTANCE_TOLERANCE = 30  # Millimeters
DRIVE_SPEED = 130  # Degrees per second
MAX_CORRECTION = 5
MAX_CORRECTION_STEP = 30  # Millimeters
SIGNATURE_COUNT = 9
STEP_LENGTH = 50  # Millimeters
TARGET_WALL_DISTANCE = 120  # Millimeters
TILE_SIZE = 450  # Millimeters
TURN_SPEED = 52  # Degrees per second
WHEEL_DIAMETER = 56  # Millimeters
  # Calculated constants
LOOP_MATCH_TOLERANCE = STEP_LENGTH / 2
WHEEL_CIRCUMFERENCE = pi * WHEEL_DIAMETER
# --- Hardware ---
  # Establish hardware ports
ev3 = EV3Brick()
left_motor = Motor(Port.B)
right_motor = Motor(Port.A)
ultrasonic_sensor = UltrasonicSensor(Port.S1)
  # Reset gyro sensor (to prevent drift)
wait(1000)
gyro_sensor = GyroSensor(Port.S2)
wait(2000)  # The 2-second pause is to ensure the robot stays still
gyro_sensor.reset_angle(0)
# --- Mapping data ---
  # General points and coordinates
wall_points = []
wall_x = []
wall_y = []
  # Robot positioning
robot_angle = 0
robot_x = 0.00
robot_y = 0.00
  # Signature point data
object_start_index = 0
signature_x = []
signature_y = []

# --- Function definitions ---

def stop_requested():
  readable, _, _ = select.select([sys.stdin], [], [], 0)
  if readable:
    sys.stdin.readline()
    return True
  return False

def wait_for_enter():
  global stop_flag
  input()
  stop_flag = True

# --- Main function loop ---
print("Mapping started.")
print("Type Ctrl+C to stop and print coordinates.")
try:
  while True:
    # --- Main loop goes here ---
except KeyboardInterrupt:
  left_motor.brake()
  right_motor.brake()
print("\n--- Mapping Stopped ---")
print("wall_points =", wall_points)
print("wall_x =", wall_x)
print("wall_y =", wall_y)
