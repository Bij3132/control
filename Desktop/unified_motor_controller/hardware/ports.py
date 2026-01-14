"""Hardware port detection and management"""

from config.constants import DM_PORT_HINT


def find_dm_port(port_hint: str = None) -> str:
    """
    Find the serial port for DM motors.
    
    Args:
        port_hint: Optional port hint (e.g., "/dev/ttyUSB0" or "COM3")
    
    Returns:
        Serial port path
    """
    port = port_hint or DM_PORT_HINT
    print(f"Using DM motor port: {port}")
    return port