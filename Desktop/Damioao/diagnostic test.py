import serial
import time
from DM_CAN import *
import numpy as np

SERIAL_PORT = 'COM9'
MOTOR_ID = 0x01
CAN_HOST_ID = 0x11

def analyze_raw_data():
    print("\n" + "="*75)
    print("   Advanced Data Format Analysis")
    print("="*75)

    motor = Motor(DM_Motor_Type.DM6006, MOTOR_ID, CAN_HOST_ID)
    ser = serial.Serial(SERIAL_PORT, 921600, timeout=0.5)
    controller = MotorControl(ser)
    controller.addMotor(motor)

    print("\nEnabling motor...")
    controller.enable(motor)
    time.sleep(0.5)

    # Clear buffer
    ser.reset_input_buffer()
    time.sleep(0.1)

    print("\n" + "="*75)
    print("Analyzing multiple frames...")
    print("="*75)

    for test_num in range(3):
        print(f"\n--- Test {test_num + 1} ---")

        # Send command
        controller.controlMIT(motor, 0, 0.1, 0, 0, 0)
        time.sleep(0.1)

        # Read all data
        raw = ser.read_all()

        if len(raw) > 0:
            print(f"Received {len(raw)} bytes:")
            hex_str = ' '.join([f'{b:02X}' for b in raw])
            print(f"HEX: {hex_str}")

            # Look for different patterns
            print("\nLooking for patterns:")

            # Pattern 1: Standard frame (0x55 0xAA)
            if raw[0] == 0x55 and raw[1] == 0xAA:
                print("  ✓ Starts with 0x55 0xAA (standard)")

            # Pattern 2: Reversed frame (0xAA at start)
            elif raw[0] == 0xAA:
                print("  ✓ Starts with 0xAA (possibly reversed)")

            # Pattern 3: Check for 0x11 (CMD byte for motor feedback)
            cmd_positions = [i for i, b in enumerate(raw) if b == 0x11]
            if cmd_positions:
                print(f"  ✓ Found 0x11 (CMD) at positions: {cmd_positions}")

            # Try to manually parse assuming different byte positions
            print("\nAttempting manual parse:")

            if len(raw) >= 16:
                # Try original format
                print("\n  Method 1: Standard format")
                try:
                    data = raw[7:15]
                    q_uint = np.uint16((np.uint16(data[1]) << 8) | data[2])
                    dq_uint = np.uint16((np.uint16(data[3]) << 4) | (data[4] >> 4))
                    tau_uint = np.uint16(((data[4] & 0xf) << 8) | data[5])

                    Q_MAX, DQ_MAX, TAU_MAX = 12.5, 45, 20
                    pos = uint_to_float(q_uint, -Q_MAX, Q_MAX, 16)
                    vel = uint_to_float(dq_uint, -DQ_MAX, DQ_MAX, 12)
                    tau = uint_to_float(tau_uint, -TAU_MAX, TAU_MAX, 12)

                    print(f"    Pos: {pos:.4f} rad, Vel: {vel:.4f} rad/s, Tau: {tau:.4f} Nm")
                except:
                    print("    Failed")

                # Try reversed byte order within data section
                print("\n  Method 2: Data section reversed")
                try:
                    data = raw[7:15]
                    data_rev = bytes(reversed(data))
                    q_uint = np.uint16((np.uint16(data_rev[1]) << 8) | data_rev[2])
                    dq_uint = np.uint16((np.uint16(data_rev[3]) << 4) | (data_rev[4] >> 4))
                    tau_uint = np.uint16(((data_rev[4] & 0xf) << 8) | data_rev[5])

                    Q_MAX, DQ_MAX, TAU_MAX = 12.5, 45, 20
                    pos = uint_to_float(q_uint, -Q_MAX, Q_MAX, 16)
                    vel = uint_to_float(dq_uint, -DQ_MAX, DQ_MAX, 12)
                    tau = uint_to_float(tau_uint, -TAU_MAX, TAU_MAX, 12)

                    print(f"    Pos: {pos:.4f} rad, Vel: {vel:.4f} rad/s, Tau: {tau:.4f} Nm")
                except:
                    print("    Failed")

                # Try completely reversed frame then parse
                print("\n  Method 3: Complete frame reversed")
                try:
                    raw_rev = bytes(reversed(raw[:16]))
                    data = raw_rev[7:15]
                    q_uint = np.uint16((np.uint16(data[1]) << 8) | data[2])
                    dq_uint = np.uint16((np.uint16(data[3]) << 4) | (data[4] >> 4))
                    tau_uint = np.uint16(((data[4] & 0xf) << 8) | data[5])

                    Q_MAX, DQ_MAX, TAU_MAX = 12.5, 45, 20
                    pos = uint_to_float(q_uint, -Q_MAX, Q_MAX, 16)
                    vel = uint_to_float(dq_uint, -DQ_MAX, DQ_MAX, 12)
                    tau = uint_to_float(tau_uint, -TAU_MAX, TAU_MAX, 12)

                    print(f"    Pos: {pos:.4f} rad, Vel: {vel:.4f} rad/s, Tau: {tau:.4f} Nm")
                except:
                    print("    Failed")

                # Try different data positions
                print("\n  Method 4: Different data byte positions")
                # The frame was: AA 11 08 11 00 00 00 11 42 4F 7F F7 FF 1E 18 55
                # Bytes 8-15 might be the data: 42 4F 7F F7 FF 1E 18 55
                try:
                    # Start from byte 8
                    data = raw[8:16]
                    print(f"    Data bytes 8-15: {' '.join([f'{b:02X}' for b in data])}")

                    q_uint = np.uint16((np.uint16(data[0]) << 8) | data[1])
                    dq_uint = np.uint16((np.uint16(data[2]) << 4) | (data[3] >> 4))
                    tau_uint = np.uint16(((data[3] & 0xf) << 8) | data[4])

                    Q_MAX, DQ_MAX, TAU_MAX = 12.5, 45, 20
                    pos = uint_to_float(q_uint, -Q_MAX, Q_MAX, 16)
                    vel = uint_to_float(dq_uint, -DQ_MAX, DQ_MAX, 12)
                    tau = uint_to_float(tau_uint, -TAU_MAX, TAU_MAX, 12)

                    print(f"    Pos: {pos:.4f} rad, Vel: {vel:.4f} rad/s, Tau: {tau:.4f} Nm")
                except Exception as e:
                    print(f"    Failed: {e}")

        time.sleep(0.2)

    # Now try to actually move the motor and see if data changes
    print("\n" + "="*75)
    print("Testing with actual motor movement...")
    print("="*75)

    ser.reset_input_buffer()

    print("\nSending position command to move motor...")
    controller.controlMIT(motor, 10.0, 0.5, 1.0, 0, 0)  # Command 1 radian position
    time.sleep(0.5)

    raw = ser.read_all()
    if len(raw) > 0:
        print(f"\nReceived {len(raw)} bytes after position command:")
        hex_str = ' '.join([f'{b:02X}' for b in raw])
        print(f"HEX: {hex_str}")

    # Disable
    print("\nDisabling motor...")
    controller.disable(motor)
    ser.close()

    print("\n" + "="*75)
    print("   Analysis Complete")
    print("="*75)

if __name__ == "__main__":
    try:
        analyze_raw_data()
    except Exception as e:
        print(f"\nError: {e}")
        import traceback
        traceback.print_exc()