from irobot_edu_sdk.backend.bluetooth import Bluetooth
from irobot_edu_sdk.robots import event, hand_over, Color, Robot, Root, Create3
from irobot_edu_sdk.music import Note
from collections import deque
import math

# robot is the instance of the robot that will allow us to call its methods.
robot = Create3(Bluetooth())

# === FLAG VARIABLES
HAS_COLLIDED = False
HAS_ARRIVED = False

# === MAZE CONSTANTS
N_X_CELLS = 3
N_Y_CELLS = 3
CELL_DIM = 50

# === ROBOT STATE VARIABLES
PREV_CELL = None
START = (0,1)
CURR_CELL = START
DESTINATION = (1,0)

# === PROXIMITY TOLERANCES
WALL_THRESHOLD = 80

# ==========================================================
# Object-Oriented Maze Representation

class Cell:
    # Represents a single cell in the maze's grid
    def __init__(self, x, y):
        # Initializes a cell with its coordinates and default attributes
        self.coords = (x, y)
        self.neighbors = []
        self.visited = False
        self.cost = 0
        self.flooded = False
class Maze:
    # Manages the grid of Cells and handles maze-wide algorithms
    def __init__(self, nXCells, nYCells):
        # Initializes the maze grid with Cell objects
        self.grid = {}
        for x in range(nXCells):
            for y in range(nYCells):
                self.grid[(x, y)] = Cell(x,y)

    def get_cell(self, coords):
        # Safely retrieves a cell object from the grid
        return self.grid.get(coords)

    def add_all_neighbors(self, nXCells, nYCells):
        # Initializes all potential neighbors for every cell
        for x in range(nXCells):
            for y in range(nYCells):
                cell = self.grid[(x, y)]

                possibleCoords = [(x - 1, y), (x, y + 1), (x + 1, y), (x, y - 1)]

                valid = [p for p in possibleCoords if p in self.grid]
                cell.neighbors = sorted(valid)
                      
    def update_neighbors(self, current_coords, navigable_neighbors):
        # Updates the neighbors for a cell based on wall detection
        currentCell = self.get_cell(current_coords)
        if currentCell == None:
            return None
        currentCell.neighbors = list(navigable_neighbors)
        for coords, cell in self.grid.items():
            if coords == current_coords:
                continue
            if coords in navigable_neighbors and current_coords not in cell.neighbors:
                cell.neighbors.append(current_coords)
            if current_coords in cell.neighbors and coords not in navigable_neighbors:
                cell.neighbors.remove(current_coords)
            
        
    def update_costs(self, goal_coords):
        # Runs the flood-fill algorithm to update the cost for every cell
        for cell in self.grid.values():
            cell.flooded = False

        goal_cell = self.get_cell(goal_coords)
        if goal_cell is None:
            return

        queue = deque([goal_cell])
        goal_cell.cost = 0
        goal_cell.flooded = True

        while queue:
            current = queue.popleft()

            for neighbor_coords in current.neighbors:
                neighbor_cell = self.get_cell(neighbor_coords)
                if neighbor_cell and not neighbor_cell.flooded:
                    neighbor_cell.flooded = True
                    neighbor_cell.cost = current.cost + 1
                    queue.append(neighbor_cell)

    def get_next_cell(self, current_coords):
        currentCell = self.get_cell(current_coords)
        if currentCell is None:
            return None
        cellNeighbors = currentCell.neighbors
        if not cellNeighbors:
            return None
        neighborCellsList = []
        for n in currentCell.neighbors:
            cell = self.get_cell(n)
            if cell:
                neighborCellsList.append(cell)

        if not neighborCellsList:
            return None

        unvisited = [c for c in neighborCellsList if not c.visited]

        if unvisited:
            best = min(unvisited, key=lambda c: c.cost)
            return best.coords

        best = min(neighborCellsList, key=lambda c: c.cost)
        return best.coords

# ==========================================================
# FAIL SAFE MECHANISMS

@event(robot.when_touched, [True, True])
async def when_either_button_touched(robot):
    global HAS_COLLIDED
    HAS_COLLIDED = True
    await robot.set_lights_rgb(255, 0, 0)
    await robot.stop()

@event(robot.when_bumped, [True, True])
async def when_either_bumped(robot):
    global HAS_COLLIDED
    HAS_COLLIDED = True
    await robot.set_lights_rgb(255, 0, 0)
    await robot.stop()

# ==========================================================
# Helper Functions

def getRobotOrientation(heading):
    heading = heading % 360
    if 45 <= heading < 135:
        return "N"
    elif 135 <= heading < 225:
        return "W"
    elif 225 <= heading < 315:
        return "S"
    else:
        return "E"

def get_target_heading_angle(dx, dy):
    """Returns the target heading (0=E, 90=N, 180=W, 270=S) for the delta (dx, dy)."""
    if dx == 1: return 0.0      # East
    if dx == -1: return 180.0    # West
    if dy == 1: return 90.0     # North
    if dy == -1: return 270.0    # South
    return None


def getPotentialNeighbors(currCell, orient):
    x, y = currCell
    if orient == "N":
        left  = (x - 1, y)
        front = (x, y + 1)
        right = (x + 1, y)
        back  = (x, y - 1)
    elif orient == "E":
        left  = (x, y + 1)
        front = (x + 1, y)
        right = (x, y - 1)
        back  = (x - 1, y)
    elif orient == "S":
        left  = (x + 1, y)
        front = (x, y - 1)
        right = (x - 1, y)
        back  = (x, y + 1)
    elif orient == "W":
        left  = (x, y - 1)
        front = (x - 1, y)
        right = (x, y + 1)
        back  = (x + 1, y)
    else:
        left = (x - 1, y)
        front = (x, y + 1)
        right = (x + 1, y)
        back = (x, y - 1)
    return [left, front, right, back]

def getWallConfiguration(IR0, IR3, IR6, threshold):
    left = IR0 > threshold
    front = IR3 > threshold
    right = IR6 > threshold
    return [left, front, right]
    

def getNavigableNeighbors(wallsAroundCell, possibleNeighbors, prevCell, nXCells, nYCells):
    navigable = []
    leftWall, frontWall, rightWall = wallsAroundCell
    leftN, frontN, rightN, backN = possibleNeighbors
    if prevCell is not None and prevCell == backN:
        navigable.append(backN)
    if not leftWall and 0 <= leftN[0] < nXCells and 0 <= leftN[1] < nYCells:
        navigable.append(leftN)
    if not frontWall and 0 <= frontN[0] < nXCells and 0 <= frontN[1] < nYCells:
        navigable.append(frontN)
    if not rightWall and 0 <= rightN[0] < nXCells and 0 <= rightN[1] < nYCells:
        navigable.append(rightN)
    return navigable
    

def checkCellArrived(currentCell, dest):
    return currentCell == dest


# ==========================================================
# INITIALIZE MAZE OBJECT

# Create an instance of the Maze class
maze = Maze(N_X_CELLS, N_Y_CELLS)

# Mark the starting cell as visited within the maze object
maze.get_cell(CURR_CELL).visited = True

# ==========================================================
# EXPLORATION AND NAVIGATION

async def navigateToNextCell(robot, nextCell, CELL_DIM):
    global maze, PREV_CELL, CURR_CELL

    # 1. Calculate Delts and Target Heading
    nx, ny = nextCell
    sx, sy = CURR_CELL
    dx, dy = nx - sx, ny - sy
    
    target_heading = get_target_heading_angle(dx, dy)
    if target_heading is None:
        print("Error: Next cell is not adjacent.")
        # Return current orientation if target is invalid
        return getRobotOrientation((await robot.get_position()).heading) 

    # 2. Get Current Heading and Calculate Turn
    current_heading = (await robot.get_position()).heading % 360
    
    angle_diff = target_heading - current_heading
    if angle_diff > 180:
        angle_diff -= 360
    elif angle_diff <= -180:
        angle_diff += 360
    
    # 3. Execute Turn
    if angle_diff != 0:
        if angle_diff > 0:
            await robot.turn_right(angle_diff)
        else:
            await robot.turn_left(abs(angle_diff))

    # 4. Execute Move
    await robot.move(CELL_DIM)
    
    # 5. Update State and Robot Position (CRUCIAL FIX)
    PREV_CELL = CURR_CELL
    CURR_CELL = nextCell
    maze.get_cell(CURR_CELL).visited = True
    
    # Reset robot's internal position to the center of the new cell
    # This keeps your discrete maze grid and the robot's internal coordinates synchronized.
    new_robot_x = nx * CELL_DIM
    new_robot_y = ny * CELL_DIM
    await robot.navigate_to(new_robot_x, new_robot_y, target_heading)
    
    # Optional visual feedback
    await robot.set_lights_blink_rgb(251, 116, 168) # Pink blink
    await robot.wait(0.5)
    await robot.set_lights_rgb(0, 0, 255) # Back to Blue
    
    # Return the new final orientation
    return getRobotOrientation(target_heading)
        
        

@event(robot.when_play)
async def navigateMaze(robot):
    global HAS_COLLIDED, HAS_ARRIVED
    global PREV_CELL, CURR_CELL, START, DESTINATION
    global maze, N_X_CELLS, N_Y_CELLS, CELL_DIM, WALL_THRESHOLD
    
    # Initialization
    CURR_CELL = START
    PREV_CELL = None
    ORIENT = "N"
    maze.get_cell(CURR_CELL).visited = True
    
    # Reset robot to start cell position and initial heading
    start_x = START[0] * CELL_DIM
    start_y = START[1] * CELL_DIM
    await robot.navigate_to(start_x, start_y, 90) # Start facing North (90 degrees)
    await robot.set_lights_rgb(0, 0, 255)  # Blue lights to indicate running

    while not HAS_COLLIDED and not checkCellArrived(CURR_CELL, DESTINATION):
        # 1. SENSE
        ir_readings_object = await robot.get_ir_proximity()
        ir_readings = ir_readings_object.sensors
        
        # Correctly get the 3 relevant IR sensor readings for wall detection
        IR0 = ir_readings[0] # Left
        IR3 = ir_readings[3] # Front
        IR6 = ir_readings[6] # Right
        
        position = await robot.get_position()
        heading = position.heading
        ORIENT = getRobotOrientation(heading)
        
        # 2. PLAN (Sensing & Maze Update)
        walls = getWallConfiguration(IR0, IR3, IR6, WALL_THRESHOLD)
        potential_neighbors = getPotentialNeighbors(CURR_CELL, ORIENT)
        navigable_neighbors = getNavigableNeighbors(walls, potential_neighbors, PREV_CELL, N_X_CELLS, N_Y_CELLS)
        
        maze.update_neighbors(CURR_CELL, navigable_neighbors)
        maze.update_costs(DESTINATION)
        next_cell = maze.get_next_cell(CURR_CELL)
        
        # 3. ACT
        if next_cell is None:
            print("No path found or dead end reached.")
            break
        
        ORIENT = await navigateToNextCell(robot, next_cell, CELL_DIM)
        
    # 4. Final State
    if checkCellArrived(CURR_CELL, DESTINATION):
        HAS_ARRIVED = True
        await robot.set_lights_spin_rgb(0, 255, 0) # Spinning Green for success
        await robot.play_note(Note.A4, 0.5) 
    elif HAS_COLLIDED:
        # Handled by event handler, but ensure it stays stopped
        await robot.stop()

robot.play()
