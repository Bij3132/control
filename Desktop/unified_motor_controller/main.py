"""Main entry point for unified motor controller"""

import asyncio
from core.controller import UnifiedController


async def main():
    """Main application"""
    controller = UnifiedController()
    
    try:
        # Initialize all systems
        await controller.initialize()
        
        # Run main control loop
        await controller.run()
        
    except Exception as e:
        print(f"Error: {e}")
    finally:
        await controller.shutdown()


if __name__ == "__main__":
    asyncio.run(main())