"""Configuration constants for motors and controls"""

# CyberGear Motor IDs
CYBERGEAR_IDS = [1, 2, 3, 4]

# Motor pairs for coordinated movement
CYBERGEAR_FORWARD_PAIR = [1, 3]      # Motors that move forward
CYBERGEAR_REVERSE_PAIR = [2, 4]      # Motors that move in reverse

# Movement parameters
CYBERGEAR_DEFAULT_SPEED = 5.0        # Default movement speed
CYBERGEAR_DEFAULT_TORQUE = 2.0       # Default motor torque
CYBERGEAR_STEP_DEG = 10.0            # Step size per D-pad press (degrees)
CYBERGEAR_MIN_DEG = -90.0            # Minimum position (degrees)
CYBERGEAR_MAX_DEG = 90.0             # Maximum position (degrees)
CYBERGEAR_COMMAND_MIN_GAP = 0.05     # Minimum time between commands (seconds)

# Controller button mappings
BTN_Y = 3                             # Y button
BTN_EAST = 1                          # B/East button
BTN_LB = 4                            # LB (Left Bumper)
BTN_RB = 5                            # RB (Right Bumper)
BTN_NORTH = 2                         # X button
BTN_WEST = 0                          # A button

# Main loop timing
MAIN_LOOP_DT = 0.01                   # 10ms loop (100 Hz)

# DM Motor configuration
DM_PORT_HINT = "/dev/ttyUSB0"         # Serial port hint for DM motors (Linux/Mac)
# DM_PORT_HINT = "COM3"               # Serial port hint for DM motors (Windows)
DM_SLAVE_IDS = [1, 2]                 # DM motor slave IDs
DM_MASTER_BASE = 0                    # DM master base ID
DM_BAUDRATE = 115200                  # Serial communication baud rate
DM_MOTOR_IDS = [1, 2]                 # DM motor IDs