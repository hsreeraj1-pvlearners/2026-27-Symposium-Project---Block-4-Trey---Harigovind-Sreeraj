import random
from math import atan2, cos, degrees, floor, pi, radians, sin

from pybricks.ev3devices import GyroSensor, Motor, UltrasonicSensor
from pybricks.hubs import EV3Brick
from pybricks.parameters import Port
from pybricks.tools import wait

# --- Constants ---
  # Raw constants
DETECTION_DISTANCE = 1500  # Millimeters
DISTANCE_TOLERANCE = 30  # Millimeters
DRIVE_SPEED = 130  # Degrees per second
LANDMARK_MATCH_TOLERANCE = 75  # Millimeters
MAX_CORRECTION = 5
MAX_CORRECTION_STEP = 30  # Millimeters
SCAN_INCREMENT = 30  # Degrees
SIGNATURE_COUNT = 9
STEP_LENGTH = 50  # Millimeters
TARGET_WALL_DISTANCE = 120  # Millimeters
TILE_SIZE = 450  # Millimeters
TURN_SPEED = 52  # Degrees per second
WHEEL_DIAMETER = 56  # Millimeters
  # Tile states
POTENTIAL = "potential"
IN_PROGRESS = "in_progress"
COMPLETED = "completed"
ORIGIN = "origin"
  # Calculated constants
LOOP_MATCH_TOLERANCE = STEP_LENGTH / 2
SCAN_STEPS = 360 // SCAN_INCREMENT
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
current_tile = (0,0)
  # Grid initializing
grid = {
  (0,0: {
    "state": ORIGIN,
    "boundary": False
  }
}
  # Movement history
motion_history = []
record_motion = True
  # Robot positioning
robot_angle = 0
robot_x = 0.00
robot_y = 0.00
  # Signature point data
object_start_index = 0
signature_x = []
signature_y = []

# ======================================================================
# Function definitions
# ======================================================================

def approach_surface():
  while True:
    distance = read_surface_distance()
    if distance is None:
      return False
    difference = distance - TARGET_WALL_DISTANCE
    if abs(difference) <= DISTANCE_TOLERANCE:
      return True
    if difference < 0:
      return False
    correction = min(
      difference,
      MAX_CORRECTION_STEP
    )
    if not drive_distance(correction):
      return False

def check_loop(point_x, point_y):
  if len(signature_x) != SIGNATURE_COUNT:
    return False
  if points_collected < SIGNATURE_COUNT * 2:
    return False
  first_index = len(wall_x) - SIGNATURE_COUNT
  for i in range(SIGNATURE_COUNT - 1):
    point_index = first_index + i
    if not check_signature(
      wall_x[point_index],
      wall_y[point_index],
      i
    ):
      return False
  return check_signature(
    point_x,
    point_y,
    SIGNATURE_COUNT - 1
  )

def check_signature(point_x, point_y, signature_index):
  if signature_index < 0 or signature_index >= SIGNATURE_COUNT:
    return False
  difference_x = point_x - signature_x[signature_index]
  difference_y = point_y - signature_y[signature_index]
  distance_squared = (
    difference_x ** 2 + difference_y ** 2
  )
  return distance_squared <= LOOP_MATCH_TOLERANCE ** 2

def correct_distance():
  for i in range(MAX_CORRECTION):
    distance = read_surface_distance()
    if distance is None:
      return False
    difference = distance - TARGET_WALL_DISTANCE
    if abs(difference) <= DISTANCE_TOLERANCE:
      return True
    correction = min(
      abs(difference),
      MAX_CORRECTION_STEP
    )
    if difference > 0:
      if not drive_distance(correction):
        return False
    else:
      if not drive_distance(-correction):
        return False
  distance = read_surface_distance()
  if distance is None:
    return False
  return abs(
    distance - TARGET_WALL_DISTANCE
  ) <= DISTANCE_TOLERANCE

def correct_position_from_landmark(point_x, point_y):
  global robot_x, robot_y
  robot_x = (
    point_x
    - TARGET_WALL_DISTANCE * cos(radians(robot_angle))
  )
  robot_y = (
    point_y
    - TARGET_WALL_DISTANCE * sin(radians(robot_angle))
  )

def create_neighbor_tiles():
  for i in get_adjacent_tiles(tile):
    if i not in grid:
      grid[i] = {
        "state": POTENTIAL,
        "boundary": False
      }

def create_signature():
  global signature_x, signature_y
  signature_x = wall_x[
    object_start_index:object_start_index + SIGNATURE_COUNT
  ]
  signature_y = wall_y[
    object_start_index:object_start_index + SIGNATURE_COUNT
  ]

def drive_distance(distance):
  if distance == 0:
    return True
  previous_heading = -gyro_sensor.angle()
  previous_left = left_motor.angle()
  previous_right = right_motor.angle()
  start_left = previous_left
  start_right = previous_right
  target_distance = abs(distance)
  if distance >= 0:
    direction = 1
  else:
    direction = -1
  left_motor.run(direction * DRIVE_SPEED)
  right_motor.run(direction * DRIVE_SPEED)
  while True:
    previous_heading, previous_left, previous_right = (
      update_position(
        previous_heading,
        previous_left,
        previous_right
      )
    )
    left_travel = (
      (left_motor.angle() - start_left)
      / 360
    ) * WHEEL_CIRCUMFERENCE
    right_travel = (
      (right_motor.angle() - start_right)
      / 360
    ) * WHEEL_CIRCUMFERENCE
    average_travel = (
      direction * (left_travel + right_travel) / 2
    )
    if average_travel >= target_distance :
      break
    wait(10)
  left_motor.brake()
  right_motor.brake()
  return True

def find_landmark_match(point_x, point_y):
  closest_point = None
  closest_distance = LANDMARK_MATCH_TOLERANCE
  for x, y in wall_points:
    difference_x = point_x - x
    difference_y = point_y - y
    distance = sqrt(
      difference_x ** 2 + difference_y ** 2
    )
    if distance <= closest_distance:
      closest_distance = distance
      closest_point = (x, y)
    return closest_point

def find_tile_path(start_tile, goal_tile):
  queue = [start_tile]
  previous = {start_tile: None}
  while queue:
    current = queue.pop(0)
    if current == goal_tile:
      break
    for i in get_adjacent_tiles(current):
      if i not in grid:
        continue
      if grid[i]["boundary"]:
        continue
      if i not in previous:
        previous[i] = current
        queue.append(i)
  if goal_tile not in previous:
      return None
  path = []
  current = goal_tile
  while current is not None:
    path.append(current)
    current = previous[current]
  path.reverse()
  return path

def get_adjacent_tiles(tile):
  tile_x, tile_y = tile
  return [
    (tile_x + 1, tile_y),  # One to the right
    (tile_x - 1, tile_y),  # One to the left
    (tile_x, tile_y + 1),  # One up
    (tile_x, tile_y - 1)  # One down
  ]

def get_tile_center(tile):
  tile_x, tile_y = tile
  return (
    tile_x * TILE_SIZE,
    tile_y * TILE_SIZE
  )

def get_tile_coordinates(x, y):
  tile_x = floor((x / TILE_SIZE) + 0.5)
  tile_y = floor((y / TILE_SIZE) + 0.5)
  return tile_x, tile_y

def normalize_angle(angle):
  return (angle + 180) % 360 - 180

def plot_surface():
  distance = read_surface_distance()
  if distance is None:
    return None
  surface_x = (
    robot_x + distance * cos(radians(robot_angle))
  )
  surface_y = (
    robot_y + distance * sin(radians(robot_angle))
  )
  wall_points.append((surface_x, surface_y))
  wall_x.append(surface_x)
  wall_y.append(surface_y)
  ev3.speaker.beep(500, 500)
  return surface_x, surface_y

def read_surface_distance():
  for i in range(5):
    distance = ultrasonic_sensor.distance()
    if distance < 2550:
      return distance
  return None

def return_to_position():
  global record_motion
  record_motion = False
  for movement_type, value in reversed(motion_history):
    if movement_type == "drive":
      drive_distance(-value)
    elif movement_type == "turn":
      turn(-value)
  record_motion = True
  motion_history.clear()

def scan_tile():
  for i in range(SCAN_STEPS):
    distance = read_surface_distance()
    if distance is not None and distance <= DETECTION_DISTANCE:
      possible_x = (
        robot_x
        + distance * cos(radians(robot_angle))
      )
      possible_y = (
        robot_y
        + distance * sin(radians(robot_angle))
      )
      landmark = find_landmark_match(
        possible_x,
        possible_y
      )
      if landmark is None:
        motion_history.clear()
        if approach_surface():
          trace_surface()
        return_to_position()
    turn(SCAN_INCREMENT)

def select_next_tile():
  potential_tiles = [
    candidate
    for candidate, information in grid.items()
    if information["state"] == POTENTIAL
    and not information["boundary"]
  ]
  if not potential_tiles:
    return None
  random.shuffle(potential_tiles)
  potential_tiles.sort(
    key = lambda candidate:(
      abs(candidate[0] - tile[0])
      + abs(candidate[1] - tile[1])
    )
  )
  for candidate in potential_tiles:
    path = find_tile_path(tile, candidate)
    if path is not None:
      return candidate
  return None

def shuffle_along_surface():
  if not turn(90):
    return False
  if not drive_distance(STEP_LENGTH):
    return False
  if not turn (-90):
    return False
  return True

def stop_requested():
  readable, _, _ = select.select([sys.stdin], [], [], 0)
  if readable:
    sys.stdin.readline()
    return True
  return False

def trace_surface():
  if not create_signature():
    return False
  while True:
    if not correct_distance():
      return False
    point = plot_surface()
    if point is None:
      return False
    if check_loop(point[0], point[1]):
      return True
    if not shuffle_along_surface():
      return False

def travel_to_tile(start_tile, goal_tile):
  path = find_tile_path(start_tile, goal_tile)
  if path is None:
    return False
  for next_tile in path [1]:
    target_x, target_y = get_tile_center(next_tile)
    difference_x = target_x - robot_x
    difference_y = target_y - robot_y
    target_angle = normalize_angle(
      degrees(atan2(difference_y, difference_x))
    )
    turn(normalize_angle(target_angle - robot_angle))
    distance = sqrt(
      difference_x ** 2 + difference_y ** 2
    )
    if not drive_distance(distance):
      return False
  return True

def turn(angle):
  global robot_angle
  if angle == 0:
    return True
  starting_angle = -gyro_sensor.angle()
  target_angle = starting_angle + angle
  if angle > 0:
    left_motor.run(-TURN_SPEED)
    right_motor.run(TURN_SPEED)
  else:
    left_motor.run(TURN_SPEED)
    right_motor.run(-TURN_SPEED)
  while True:
    current_angle = -gyro_sensor.angle()
    if angle > 0 and current_angle >= target_angle:
      break
    if angle < 0 and current_angle <= target_angle:
      break
    wait(10)
  left_motor.brake()
  right_motor.brake()
  robot_angle = -gyro_sensor.angle()
  return True

def update_boundary_tiles():
  for i in grid.values():
    if information["boundary"]:
      information["state"] = BOUNDARY

def update_position(previous_heading, previous_left, previous_right):
  global robot_angle, robot_x, robot_y
  current_left = left_motor.angle()
  current_right = right_motor.angle()
  left_rotation = current_left - previous_left
  right_rotation = current_right - previous_right
  left_distance = (WHEEL_CIRCUMFERENCE * (left_rotation / 360))
  right_distance = (WHEEL_CIRCUMFERENCE * (right_rotation / 360))
  distance = (left_distance + right_distance) / 2
  current_heading = -gyro_sensor.angle()
  heading_change = current_heading - previous_heading
  if heading_change > 180:
    heading_change -= 360
  elif heading_change < -180:
    heading_change += 360
  average_heading = (heading_change / 2) + previous_heading
  robot_x += distance * cos(radians(average_heading))
  robot_y += distance * sin(radians(average_heading))
  robot_angle = current_heading
  return current_heading, current_left, current_right

def wait_for_enter():
  global stop_flag
  input()
  stop_flag = True

# ======================================================================
# Main function loop
# ======================================================================

print("Mapping started.")
print("Type Ctrl+C to stop and print coordinates.")
try:
  while True:
    grid[current_tile]["state"] = IN_PROGRESS
    print("Scanning tile:", current_tile)
    scan_tile()
    grid[current_tile]["state"] = COMPLETED
    create_neighbor_tiles(current_tile)
    update_boundary_tiles()
    next_tile = select_next_tile(current_tile)
    if next_tile is None:
      print("No reachable potential tiles remain.")
      break
    explored_tiles = sum(
      1
      for information in grid.values()
      if information["state"] in (
        IN_PROGRESS,
        COMPLETED,
        ORIGIN
      )
    )
    if explored_tiles >= MAX_EXPLORED_TILES:
      print("Exploration limit reached.")
      break
    if not travel_to_tile(current_tile, next_tile):
      print("Could not reach the next tile.")
      break
    current_tile = next_tile
except KeyboardInterrupt:
  print("Mapping interrupted.")
finally:
  left_motor.brake()
  right_motor.brake()
print("\n--- Mapping Stopped ---")
print("wall_points =", wall_points)
print("wall_x =", wall_x)
print("wall_y =", wall_y)
