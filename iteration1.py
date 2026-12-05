from math import cos, pi, radians, sin
import random

from pybricks.ev3devices import GyroSensor, Motor, UltrasonicSensor
from pybricks.hubs import EV3Brick
from pybricks.parameters import Port
from pybricks.tools import wait

# --- Constants ---
  # Raw constants
SPEED = 195  # Degrees per second
OBSTACLE_DISTANCE = 600  # Millimeters
TURN_SPEED = 104  # Degrees per second
WHEEL_DIAMETER = 56  # Millimeters
  # Calculated Constants
WHEEL_CIRCUMFERENCE = pi * WHEEL_DIAMETER
# Hardware
ev3 = EV3Brick()
left_motor = Motor(Port.B)
right_motor = Motor(Port.A)
ultrasonic_sensor = UltrasonicSensor(Port.S1)
# Reset gyro sensor (to prevent drift)
wait(1000)
gyro_sensor = GyroSensor(Port.S2)
wait(2000)  # The 2-second pause is to ensure the robot stays still
gyro_sensor.reset_angle(0)
# Robot positioning
robot_x = 0.00
robot_y = 0.00
robot_angle = 0
# Mapping data (lists)
wall_points = []
wall_x = []
wall_y = []

# --- Function Definitions ---
def drive_distance(distance):
    global robot_x, robot_y, robot_angle
    previous_heading = -gyro_sensor.angle()
    previous_left_angle = left_motor.angle()
    previous_right_angle = right_motor.angle()
    start_left_angle = previous_left_angle
    start_right_angle = previous_right_angle
    if distance >= 0:
        direction = 1
    else:
        direction = -1
    target_distance = abs(distance)
    left_motor.run(direction * SPEED)
    right_motor.run(direction * SPEED)
    while True:
        current_left_angle = left_motor.angle()
        current_right_angle = right_motor.angle()
        left_rotation = current_left_angle - previous_left_angle
        right_rotation = current_right_angle - previous_right_angle
        left_distance = (
            left_rotation / 360
        ) * WHEEL_CIRCUMFERENCE
        right_distance = (
            right_rotation / 360
        ) * WHEEL_CIRCUMFERENCE
        movement_distance = (
            left_distance + right_distance
        ) / 2
        current_heading = -gyro_sensor.angle()
        heading_change = current_heading - previous_heading
        if heading_change > 180:
            heading_change -= 360
        elif heading_change < -180:
            heading_change += 360
        average_heading = (
            previous_heading + heading_change / 2
        )
        robot_x += (
            movement_distance * cos(radians(average_heading))
        )
        robot_y += (
            movement_distance * sin(radians(average_heading))
        )
        robot_angle = current_heading
        previous_heading = current_heading
        previous_left_angle = current_left_angle
        previous_right_angle = current_right_angle
        left_travel = (
            (current_left_angle - start_left_angle) / 360
        ) * WHEEL_CIRCUMFERENCE
        right_travel = (
            (current_right_angle - start_right_angle) / 360
        ) * WHEEL_CIRCUMFERENCE
        average_travel = direction * (
            left_travel + right_travel
        ) / 2
        if average_travel >= target_distance:
            break
        wait(10)
    left_motor.brake()
    right_motor.brake()

def drive_until_obstacle():
  global robot_x, robot_y, robot_angle
  previous_heading = -gyro_sensor.angle()
  previous_left_angle = left_motor.angle()
  previous_right_angle = right_motor.angle()
  left_motor.run(SPEED)
  right_motor.run(SPEED)
  while True:
    current_left_angle = left_motor.angle()
    current_right_angle = right_motor.angle()
    left_rotation = current_left_angle - previous_left_angle
    right_rotation = current_right_angle - previous_right_angle
    left_distance = ((left_rotation / 360) * WHEEL_CIRCUMFERENCE)
    right_distance = ((right_rotation / 360) * WHEEL_CIRCUMFERENCE)
    distance = (left_distance + right_distance) / 2
    current_heading = -gyro_sensor.angle()
    average_heading = (current_heading + previous_heading) / 2
    robot_x += distance * cos(radians(average_heading))
    robot_y += distance * sin(radians(average_heading))
    robot_angle = current_heading
    previous_heading = current_heading
    previous_left_angle = current_left_angle
    previous_right_angle = current_right_angle
    if ultrasonic_sensor.distance() < OBSTACLE_DISTANCE:
      break
    wait(10)
  left_motor.brake()
  right_motor.brake()

def plot_obstacle():
  distance = ultrasonic_sensor.distance()
  obstacle_x = (robot_x + (distance * cos(radians(robot_angle))))
  obstacle_y = (robot_y + (distance * sin(radians(robot_angle))))
  wall_points.append((obstacle_x, obstacle_y))
  wall_x.append(obstacle_x)
  wall_y.append(obstacle_y)
  ev3.speaker.beep(frequency = 500, duration = 500)
  drive_distance(-100)
  wait(1000)

def stop_requested():
  readable, _, _ = select.select([sys.stdin], [], [], 0)
  if readable:
    sys.stdin.readline()
    return True
  return False

def turn(angle):
  global robot_angle
  starting_angle = -gyro_sensor.angle()
  target_angle = starting_angle + angle  
  if angle > 0:
    left_motor.run(-TURN_SPEED)
    right_motor.run(TURN_SPEED)
  elif angle < 0:
    left_motor.run(TURN_SPEED)
    right_motor.run(-TURN_SPEED)
  else:
    return True
  while True:
    current_angle = -gyro_sensor.angle()
    if angle > 0 and current_angle >= target_angle:
      break
    elif angle < 0 and current_angle <= target_angle:
      break
    wait(10)
  left_motor.brake()
  right_motor.brake()
  robot_angle = -gyro_sensor.angle()

def wait_for_enter():
  global stop_flag
  input()
  stop_flag = True

# --- Main function loop ---
print("Mapping started.")
print("Type Ctrl+C to stop and print coordinates.")
try:
  while True:
    drive_until_obstacle()
    plot_obstacle()
    random_angle = random.randint(-180, 180)
    turn(random_angle)
except KeyboardInterrupt:
  left_motor.brake()
  right_motor.brake()
print("\n--- Mapping Stopped ---")
print("wall_points =", wall_points)
print("wall_x =", wall_x)
print("wall_y =", wall_y)
