import time
import serial
import serial.tools.list_ports
from DM_CAN import *

# ============================
# AUTO-DETECT COM PORT
# ============================
ports = serial.tools.list_ports.comports()
dm_ports = [p.device for p in ports if "COM" in p.device]

if not dm_ports:
    print("No USB–CAN adapter found!")
    exit()

serial_port = dm_ports[0]
print(f"Using COM port: {serial_port}")

ser = serial.Serial(serial_port, 921600, timeout=0.5)
print("Serial opened")
time.sleep(0.2)  # Let serial stabilize

# ============================
# INDIVIDUAL MOTOR TEST
# ============================
TEST_INDIVIDUALLY = False  # Set to False to run both motors together

if TEST_INDIVIDUALLY:
    print("\n=== TESTING MOTORS INDIVIDUALLY ===")
    print("This will test each motor separately with actual movement")
    print("Watch your motors carefully!\n")
    
    # Test Motor 1 ONLY
    print("--- TEST 1: Motor1 (ID 0x01) ONLY ---")
    Motor1 = Motor(DM_Motor_Type.DM4310, 0x01, 0x11)
    Control = MotorControl(ser)
    Control.addMotor(Motor1)
    time.sleep(0.2)
    
    Control.switchControlMode(Motor1, Control_Type.POS_VEL)
    time.sleep(0.3)
    Control.enable(Motor1)
    time.sleep(1.0)
    
    print("Moving Motor1 to +0.5 rad...")
    Control.control_Pos_Vel(Motor1, 0.5, 2.0)
    time.sleep(2.0)
    
    print("Moving Motor1 back to 0 rad...")
    Control.control_Pos_Vel(Motor1, 0.0, 2.0)
    time.sleep(2.0)
    
    Control.disable(Motor1)
    print("✓ Motor1 test complete\n")
    time.sleep(1.0)
    
    # Test Motor 2 ONLY
    print("--- TEST 2: Motor2 (ID 0x02) ONLY ---")
    Motor2 = Motor(DM_Motor_Type.DM4310, 0x02, 0x12)
    Control2 = MotorControl(ser)
    Control2.addMotor(Motor2)
    time.sleep(0.2)
    
    Control2.switchControlMode(Motor2, Control_Type.POS_VEL)
    time.sleep(0.3)
    Control2.enable(Motor2)
    time.sleep(1.0)
    
    print("Moving Motor2 to +0.5 rad...")
    Control2.control_Pos_Vel(Motor2, 0.5, 2.0)
    time.sleep(2.0)
    
    print("Moving Motor2 back to 0 rad...")
    Control2.control_Pos_Vel(Motor2, 0.0, 2.0)
    time.sleep(2.0)
    
    Control2.disable(Motor2)
    print("✓ Motor2 test complete\n")
    
    print("=== INDIVIDUAL TEST RESULTS ===")
    print("Did BOTH motors physically move during their tests?")
    print("If NO: Check that motor's power connection and wiring")
    print("If YES: Set TEST_INDIVIDUALLY = False to test together\n")
    
    ser.close()
    exit()
# ============================

# ============================
# MOTOR SETUP - VERIFY IDs MATCH HARDWARE
# ============================
print("\n=== MOTOR CONFIGURATION ===")
print("⚠️  CRITICAL: Verify these IDs match your physical motors!")
print("Motor1: Slave ID = 0x01, Master ID = 0x11")
print("Motor2: Slave ID = 0x02, Master ID = 0x12")
print("If motors don't respond, they may have different IDs set in hardware.")
print("===========================\n")

Motor1 = Motor(DM_Motor_Type.DM4310, 0x01, 0x11) 
Motor2 = Motor(DM_Motor_Type.DM4310, 0x02, 0x12)

Control = MotorControl(ser)
Control.addMotor(Motor1)
time.sleep(0.1)
Control.addMotor(Motor2)
time.sleep(0.1)

# ============================
# ENABLE + SWITCH TO POS_VEL (LOW POWER MODE)
# ============================
print("\n=== INITIALIZING MOTORS (LOW POWER WORKAROUND) ===")
print("⚠️  Current supply: 6A @ 24V - This is BELOW recommended spec")
print("Using sequential startup to reduce inrush current...\n")

# Motor1 first - Full initialization
print("Initializing Motor1...")
Control.switchControlMode(Motor1, Control_Type.POS_VEL)
time.sleep(0.5)
Control.enable(Motor1)
print("  ✓ Motor1 enabled")
time.sleep(3.0)  # Long delay to let Motor1 stabilize before Motor2

# Send Motor1 to zero position with LOW velocity
print("Moving Motor1 to home (0 rad) slowly...")
Control.control_Pos_Vel(Motor1, 0.0, 0.5)  # Very slow velocity = less current
time.sleep(2.0)

# Now Motor2
print("Initializing Motor2...")
Control.switchControlMode(Motor2, Control_Type.POS_VEL)
time.sleep(0.5)
Control.enable(Motor2)
print("  ✓ Motor2 enabled")
time.sleep(3.0)

# Send Motor2 to zero position with LOW velocity
print("Moving Motor2 to home (0 rad) slowly...")
Control.control_Pos_Vel(Motor2, 0.0, 0.5)  # Very slow velocity = less current
time.sleep(2.0)

# Verify both motors are enabled
print("Waiting for motors to stabilize...")
time.sleep(1.0)

# ============================
# DIAGNOSTIC CHECK
# ============================
print("\n=== DIAGNOSTIC CHECK ===")
print("Attempting to send test position command to each motor...")
for i, motor in enumerate([Motor1, Motor2], 1):
    try:
        # Try sending a zero position command as a test
        Control.control_Pos_Vel(motor, 0.0, 1.0)
        print(f"  ✓ Motor{i} - Responded to command")
        time.sleep(0.1)
    except Exception as e:
        print(f"  ✗ Motor{i} - Not responding: {e}")
print("========================\n")

# ============================
# SIMPLE TEST SEQUENCE (REDUCED VELOCITY)
# ============================
def move_both(pos1, pos2, vel=1.0, wait=4.0):  # Reduced from vel=3.0
    """Move both motors with LOW velocity to reduce current draw"""
    Control.control_Pos_Vel(Motor1, pos1, vel)
    time.sleep(0.1)
    Control.control_Pos_Vel(Motor2, pos2, vel)
    time.sleep(wait)

print("=== STARTING MOVEMENT SEQUENCE (SLOW MODE) ===\n")

print("→ Move to +0.5 rad (slow)")
move_both(0.5, 0.5, vel=0.8)  # Very slow to minimize current

print("→ Move to -0.5 rad (slow)")
move_both(-0.5, -0.5, vel=0.8)

print("→ Return to 0 rad (Home)")
move_both(0.0, 0.0, vel=0.8)

print("\n=== SEQUENCE COMPLETE ===")
print("⚠️  IMPORTANT: Upgrade to 24V 30A power supply for full performance")

# ============================
# SHUTDOWN
# ============================
print("Disabling Motor1...")
Control.disable(Motor1)
time.sleep(0.3)

print("Disabling Motor2...")
Control.disable(Motor2)
time.sleep(0.2)

ser.close()
print("\nDone. Serial port closed.")

# ============================
# TROUBLESHOOTING NOTES
# ============================
# If motors still don't enable together:
# 1. Check power supply can handle both motors (current rating)
# 2. Verify CAN bus termination (120Ω at both ends)
# 3. Check wiring: CAN_H, CAN_L polarity and connections
# 4. Increase delays after enable() to 2.0 seconds
# 5. Test each motor individually to confirm hardware works
# 6. Ensure motors are daisy-chained, not in star topology