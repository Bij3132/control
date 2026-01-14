#!/usr/bin/env python3
"""
ROV Swerve Drive Control
D-Pad: Drive motors | L-Stick: Home drive angle | ABXY: Transform steering
Each wheel has 2 motors: Drive (speed + angle) + Steering (OPEN/CLOSED)
"""

import pygame
import math
from dataclasses import dataclass

pygame.init()

@dataclass
class Wheel:
    id: int
    # Drive motor (rotation speed AND positioning angle)
    drive_speed: float = 0.0
    drive_angle: float = 0.0  # Positioning angle for homing (0°, 120°, 240°)
    drive_position: float = 0.0  # Visual rotation for display
    drive_homing: bool = False
    drive_target: float = 0.0
    
    # Steering motor (wheel orientation) - OPEN/CLOSED states
    steering_state: str = "CLOSED"  # "OPEN" or "CLOSED"
    steering_angle: float = 0.0  # Visual angle (0° = CLOSED, 90° = OPEN)
    steering_target: float = 0.0
    steering_transforming: bool = False

class Controller:
    def __init__(self):
        pygame.joystick.init()
        self.joy = None
        if pygame.joystick.get_count() > 0:
            self.joy = pygame.joystick.Joystick(0)
            self.joy.init()
            print(f"✅ Connected: {self.joy.get_name()}")
        else:
            print("⚠️ No controller")
        
        self.prev_sticks = {'L': (0,0), 'R': (0,0)}
        self.prev_buttons = {}
    
    def get_dpad(self):
        if not self.joy or self.joy.get_numhats() == 0:
            return (0, 0)
        return self.joy.get_hat(0)
    
    def get_stick(self, stick='L'):
        if not self.joy:
            return (0, 0)
        if stick == 'L':
            x = self.joy.get_axis(0)
            y = -self.joy.get_axis(1)
        else:
            x = self.joy.get_axis(2) if self.joy.get_numaxes() > 2 else 0
            y = -self.joy.get_axis(3) if self.joy.get_numaxes() > 3 else 0
        
        if abs(x) < 0.15: x = 0
        if abs(y) < 0.15: y = 0
        return (x, y)
    
    def stick_triggered(self, stick='L'):
        x, y = self.get_stick(stick)
        prev_x, prev_y = self.prev_sticks[stick]
        self.prev_sticks[stick] = (x, y)
        
        triggered = {}
        triggered['up'] = y > 0.5 and prev_y <= 0.5
        triggered['down'] = y < -0.5 and prev_y >= -0.5
        triggered['left'] = x < -0.5 and prev_x >= -0.5
        triggered['right'] = x > 0.5 and prev_x <= 0.5
        
        return triggered
    
    def button_pressed(self, button_id):
        if not self.joy or button_id >= self.joy.get_numbuttons():
            return False
        
        current = self.joy.get_button(button_id)
        prev = self.prev_buttons.get(button_id, False)
        self.prev_buttons[button_id] = current
        
        return current and not prev
    
    def get_abxy_buttons(self):
        return {
            'A': self.button_pressed(0),
            'B': self.button_pressed(1),
            'X': self.button_pressed(2),
            'Y': self.button_pressed(3)
        }
    
    def get_shoulder_buttons(self):
        """Get R1/R2 shoulder buttons (buttons 5 and 7 on most controllers)"""
        return {
            'R1': self.button_pressed(5),  # Right bumper
            'R2': self.button_pressed(7)   # Right trigger
        }

class ROV:
    def __init__(self):
        self.ctrl = Controller()
        self.wheels = [Wheel(i) for i in range(1, 5)]
        self.max_speed = 100.0  # Max drive speed %
        self.speed_multiplier = 1.0  # Speed control multiplier (0.25 to 2.0)
        
        # Initialize all wheels in CLOSED state (0°)
        for wheel in self.wheels:
            wheel.steering_state = "CLOSED"
            wheel.steering_angle = 0.0
    
    def update(self):
        pygame.event.pump()
        
        # R1/R2 controls: Adjust drive speed multiplier
        shoulders = self.ctrl.get_shoulder_buttons()
        if shoulders['R1']:  # Increase speed
            self.speed_multiplier = min(2.0, self.speed_multiplier + 0.1)
            print(f"⚡ Speed increased to {self.speed_multiplier * 100:.0f}%")
        if shoulders['R2']:  # Decrease speed
            self.speed_multiplier = max(0.25, self.speed_multiplier - 0.1)
            print(f"🐌 Speed decreased to {self.speed_multiplier * 100:.0f}%")
        
        # D-Pad controls DRIVE MOTORS (speed/direction)
        x, y = self.ctrl.get_dpad()
        
        # Update drive speeds based on D-Pad with speed multiplier
        for wheel in self.wheels:
            if wheel.id in [1, 2]:  # Left wheels
                wheel.drive_speed = (y + x) * self.max_speed * self.speed_multiplier
            else:  # Right wheels
                wheel.drive_speed = (y - x) * self.max_speed * self.speed_multiplier
            
            # Update drive positioning angle when NOT homing (tracks actual position)
            if not wheel.drive_homing:
                wheel.drive_angle = (wheel.drive_angle + wheel.drive_speed * 0.5) % 360
            
            # Update visual drive position (continuous rotation for display)
            wheel.drive_position = (wheel.drive_position + wheel.drive_speed * 0.5) % 360
        
        # Update DRIVE MOTOR HOMING (positioning angle)
        for wheel in self.wheels:
            if wheel.drive_homing:
                # Smoothly rotate to target angle
                diff = (wheel.drive_target - wheel.drive_angle + 180) % 360 - 180
                if abs(diff) < 2:
                    wheel.drive_angle = wheel.drive_target
                    wheel.drive_homing = False
                    print(f"✅ Wheel {wheel.id} drive homing complete at {wheel.drive_angle}°")
                else:
                    wheel.drive_angle = (wheel.drive_angle + diff * 0.1) % 360
        
        # Update STEERING MOTORS (transform between OPEN/CLOSED)
        for wheel in self.wheels:
            if wheel.steering_transforming:
                # Smoothly rotate to target angle
                diff = (wheel.steering_target - wheel.steering_angle + 180) % 360 - 180
                if abs(diff) < 2:
                    wheel.steering_angle = wheel.steering_target
                    wheel.steering_transforming = False
                    state_name = "OPEN" if wheel.steering_target == 90 else "CLOSED"
                    wheel.steering_state = state_name
                    print(f"✅ Wheel {wheel.id} transformation complete: {wheel.steering_state}")
                else:
                    wheel.steering_angle = (wheel.steering_angle + diff * 0.1) % 360
        
        # LEFT Stick controls: Home individual DRIVE wheels to preset angles
        trig = self.ctrl.stick_triggered('L')
        if trig['up']:
            self.home_drive_wheel(1)
        if trig['left']:
            self.home_drive_wheel(2)
        if trig['right']:
            self.home_drive_wheel(3)
        if trig['down']:
            self.home_drive_wheel(4)
        
        # ABXY: Toggle individual wheel OPEN/CLOSED (transform state)
        buttons = self.ctrl.get_abxy_buttons()
        if buttons['Y']:  # Y = Wheel 1
            self.toggle_wheel_state(1)
        if buttons['X']:  # X = Wheel 2
            self.toggle_wheel_state(2)
        if buttons['B']:  # B = Wheel 3
            self.toggle_wheel_state(3)
        if buttons['A']:  # A = Wheel 4
            self.toggle_wheel_state(4)
    
    def home_drive_wheel(self, wheel_id):
        """Home individual drive wheel to nearest preset angle (0°, 120°, 240°)"""
        wheel = self.wheels[wheel_id - 1]
        
        if wheel.drive_homing:
            return  # Already homing, ignore
        
        # Find nearest home position
        homes = [0, 120, 240]
        pos = wheel.drive_angle % 360
        nearest = min(homes, key=lambda h: min(abs(pos - h), 360 - abs(pos - h)))
        
        wheel.drive_homing = True
        wheel.drive_target = nearest
        print(f"🏠 Wheel {wheel_id}: Drive motor homing to {nearest}°")
    
    def toggle_wheel_state(self, wheel_id):
        """Toggle individual wheel between OPEN (90°) and CLOSED (0°) states"""
        wheel = self.wheels[wheel_id - 1]
        
        if wheel.steering_transforming:
            return  # Already in motion, ignore
        
        # Toggle state
        if wheel.steering_state == "CLOSED":
            new_state = "OPEN"
            target_angle = 90.0
        else:
            new_state = "CLOSED"
            target_angle = 0.0
        
        wheel.steering_transforming = True
        wheel.steering_target = target_angle
        print(f"🔄 Wheel {wheel_id}: Transforming to {new_state} ({target_angle}°)")

class GUI:
    def __init__(self):
        self.screen = pygame.display.set_mode((1000, 650))
        pygame.display.set_caption("ROV Swerve Drive - Dual Motor Control")
        self.font = pygame.font.Font(None, 36)
        self.small_font = pygame.font.Font(None, 24)
        self.tiny_font = pygame.font.Font(None, 18)
        self.rov = ROV()
        self.clock = pygame.time.Clock()
    
    def draw_wheel(self, x, y, wheel):
        # Outer steering housing (shows steering angle - transform motor)
        housing_points = []
        for i in range(4):
            angle = math.radians(wheel.steering_angle + i * 90)
            px = x + 55 * math.cos(angle)
            py = y + 55 * math.sin(angle)
            housing_points.append((px, py))
        
        # Color based on steering state
        if wheel.steering_transforming:
            color = (255, 200, 0)  # Yellow when transforming
        elif wheel.steering_state == "OPEN":
            color = (0, 255, 100)  # Green when open
        else:
            color = (100, 100, 150)  # Blue-grey when closed
        
        pygame.draw.polygon(self.screen, color, housing_points, 3)
        
        # Inner wheel (shows drive rotation)
        wheel_color = (80, 80, 80)
        if wheel.drive_homing:
            wheel_color = (255, 0, 255)  # Magenta when homing
        pygame.draw.circle(self.screen, wheel_color, (x, y), 40, 0)
        
        # Drive positioning angle indicator (cyan line at current angle)
        pos_angle = math.radians(wheel.drive_angle)
        pos_x = x + 38 * math.cos(pos_angle)
        pos_y = y + 38 * math.sin(pos_angle)
        pygame.draw.line(self.screen, (0, 255, 255), (x, y), (pos_x, pos_y), 5)
        
        # Drive rotation indicator (yellow line - visual only)
        drive_angle = math.radians(wheel.drive_position)
        drive_x = x + 30 * math.cos(drive_angle)
        drive_y = y + 30 * math.sin(drive_angle)
        pygame.draw.line(self.screen, (255, 200, 0), (x, y), (drive_x, drive_y), 3)
        
        # Steering direction arrow
        steer_angle = math.radians(wheel.steering_angle)
        arrow_x = x + 50 * math.cos(steer_angle)
        arrow_y = y + 50 * math.sin(steer_angle)
        pygame.draw.line(self.screen, (150, 150, 255), (x, y), (arrow_x, arrow_y), 3)
        
        # Draw arrowhead
        arrow_size = 10
        left_angle = steer_angle + math.radians(150)
        right_angle = steer_angle - math.radians(150)
        left_x = arrow_x + arrow_size * math.cos(left_angle)
        left_y = arrow_y + arrow_size * math.sin(left_angle)
        right_x = arrow_x + arrow_size * math.cos(right_angle)
        right_y = arrow_y + arrow_size * math.sin(right_angle)
        pygame.draw.polygon(self.screen, (150, 150, 255), [(arrow_x, arrow_y), (left_x, left_y), (right_x, right_y)])
        
        # Labels
        name = self.small_font.render(f"Wheel {wheel.id}", True, (255, 255, 255))
        self.screen.blit(name, (x - 40, y - 90))
        
        # State indicator
        state_color = (0, 255, 100) if wheel.steering_state == "OPEN" else (150, 150, 200)
        state_txt = self.small_font.render(wheel.steering_state, True, state_color)
        self.screen.blit(state_txt, (x - 30, y + 65))
        
        # Drive info
        drive_txt = self.tiny_font.render(f"Drive: {wheel.drive_speed:.0f}%", True, (255, 200, 0))
        self.screen.blit(drive_txt, (x - 40, y + 88))
        
        angle_txt = self.tiny_font.render(f"Angle: {wheel.drive_angle:.0f}°", True, (0, 255, 255))
        self.screen.blit(angle_txt, (x - 40, y + 105))
        
        if wheel.steering_transforming:
            trans_txt = self.tiny_font.render("TRANSFORMING", True, (255, 200, 0))
            self.screen.blit(trans_txt, (x - 50, y + 122))
        elif wheel.drive_homing:
            home_txt = self.tiny_font.render("HOMING", True, (255, 0, 255))
            self.screen.blit(home_txt, (x - 30, y + 122))
    
    def draw_dpad(self, x, y):
        dpad = self.rov.ctrl.get_dpad()
        
        pygame.draw.rect(self.screen, (50, 50, 50), (x-20, y-20, 40, 40))
        
        # Up
        color = (0, 255, 0) if dpad[1] == 1 else (100, 100, 100)
        pygame.draw.polygon(self.screen, color, [(x, y-50), (x-20, y-20), (x+20, y-20)])
        
        # Down
        color = (0, 255, 0) if dpad[1] == -1 else (100, 100, 100)
        pygame.draw.polygon(self.screen, color, [(x, y+50), (x-20, y+20), (x+20, y+20)])
        
        # Left
        color = (0, 255, 0) if dpad[0] == -1 else (100, 100, 100)
        pygame.draw.polygon(self.screen, color, [(x-50, y), (x-20, y-20), (x-20, y+20)])
        
        # Right
        color = (0, 255, 0) if dpad[0] == 1 else (100, 100, 100)
        pygame.draw.polygon(self.screen, color, [(x+50, y), (x+20, y-20), (x+20, y+20)])
        
        label = self.small_font.render("Drive Control", True, (255, 255, 255))
        self.screen.blit(label, (x - 60, y - 90))
    
    def draw_stick(self, x, y, stick_name):
        stick_x, stick_y = self.rov.ctrl.get_stick(stick_name)
        
        pygame.draw.circle(self.screen, (100, 100, 100), (x, y), 50, 2)
        
        pos_x = x + int(stick_x * 35)
        pos_y = y - int(stick_y * 35)
        pygame.draw.circle(self.screen, (0, 150, 255), (pos_x, pos_y), 15)
        
        if stick_name == 'L':
            label = self.small_font.render(f"{stick_name}-Stick", True, (255, 255, 255))
            self.screen.blit(label, (x - 40, y - 80))
            
            sub = self.tiny_font.render("Homing", True, (150, 150, 150))
            self.screen.blit(sub, (x - 25, y - 62))
            
            dirs = ["↑W1", "←W2", "→W3", "↓W4"]
            positions = [(x, y-70), (x-70, y), (x+70, y), (x, y+70)]
            for dir_text, pos in zip(dirs, positions):
                txt = self.tiny_font.render(dir_text, True, (150, 150, 150))
                self.screen.blit(txt, (pos[0]-12, pos[1]-8))
        else:
            label = self.small_font.render(f"{stick_name}-Stick", True, (255, 255, 255))
            self.screen.blit(label, (x - 40, y - 80))
            
            sub = self.tiny_font.render("(unused)", True, (100, 100, 100))
            self.screen.blit(sub, (x - 25, y - 62))
    
    def draw_abxy_buttons(self, x, y):
        buttons = self.rov.ctrl.get_abxy_buttons()
        
        label = self.small_font.render("Toggle", True, (255, 255, 255))
        self.screen.blit(label, (x - 30, y - 85))
        
        sub = self.tiny_font.render("(Open/Close)", True, (150, 150, 150))
        self.screen.blit(sub, (x - 40, y - 67))
        
        button_info = [
            ('Y', x, y - 40, 'W1', (255, 200, 0)),      # Top
            ('B', x + 40, y, 'W3', (255, 50, 50)),       # Right
            ('A', x, y + 40, 'W4', (100, 255, 100)),      # Bottom
            ('X', x - 40, y, 'W2', (100, 150, 255))     # Left
        ]
        
        for btn_name, btn_x, btn_y, wheel_label, color in button_info:
            is_pressed = buttons[btn_name]
            radius = 18 if is_pressed else 15
            
            pygame.draw.circle(self.screen, color, (btn_x, btn_y), radius)
            pygame.draw.circle(self.screen, (255, 255, 255), (btn_x, btn_y), radius, 2)
            
            btn_txt = self.small_font.render(btn_name, True, (0, 0, 0))
            txt_rect = btn_txt.get_rect(center=(btn_x, btn_y))
            self.screen.blit(btn_txt, txt_rect)
            
            wheel_txt = self.tiny_font.render(wheel_label, True, (200, 200, 200))
            self.screen.blit(wheel_txt, (btn_x - 12, btn_y + 25))
    
    def draw_legend(self):
        y_start = 540
        
        # Speed indicator
        speed_pct = self.rov.speed_multiplier * 100
        speed_txt = self.small_font.render(f"Drive Speed: {speed_pct:.0f}%", True, (255, 255, 100))
        self.screen.blit(speed_txt, (30, y_start))
        
        # Speed bar
        bar_width = 200
        bar_height = 15
        bar_x = 200
        bar_y = y_start + 5
        pygame.draw.rect(self.screen, (60, 60, 60), (bar_x, bar_y, bar_width, bar_height))
        fill_width = int(bar_width * (self.rov.speed_multiplier / 2.0))
        pygame.draw.rect(self.screen, (255, 255, 0), (bar_x, bar_y, fill_width, bar_height))
        pygame.draw.rect(self.screen, (150, 150, 150), (bar_x, bar_y, bar_width, bar_height), 2)
        
        # R1/R2 labels
        r1_txt = self.tiny_font.render("R1: Speed+", True, (150, 255, 150))
        r2_txt = self.tiny_font.render("R2: Speed-", True, (255, 150, 150))
        self.screen.blit(r1_txt, (bar_x + bar_width + 15, bar_y - 2))
        self.screen.blit(r2_txt, (bar_x + bar_width + 15, bar_y + 10))
        
        y_start = 580
        legends = [
            ("D-Pad", "Drive wheels forward/back/turn", (255, 200, 0)),
            ("R1/R2", "Speed control (25%-200%)", (255, 255, 100)),
            ("L-Stick", "Home drive wheel angle to 0°/120°/240°", (0, 255, 255)),
            ("ABXY", "Transform steering - toggle OPEN (90°) / CLOSED (0°)", (100, 255, 100))
        ]
        
        for i, (control, desc, color) in enumerate(legends):
            y = y_start + i * 25
            ctrl_txt = self.small_font.render(control + ":", True, color)
            desc_txt = self.tiny_font.render(desc, True, (200, 200, 200))
            self.screen.blit(ctrl_txt, (30, y))
            self.screen.blit(desc_txt, (120, y + 3))
    
    def run(self):
        running = True
        print("\n🎮 ROV Swerve Drive Control Started")
        print("=" * 60)
        print("DUAL MOTOR SYSTEM:")
        print("  Each wheel module has 2 motors:")
        print("    - DRIVE motor: Rotates wheel (speed) + positioning angle")
        print("    - STEERING motor: Transforms wheel orientation (OPEN/CLOSED)")
        print("\nCONTROLS:")
        print("  D-Pad: Drive wheels forward/back/turn")
        print("  R1: Increase drive speed (25% to 200%)")
        print("  R2: Decrease drive speed (25% to 200%)")
        print("  L-Stick: HOME drive wheel angle (↑W1 ←W2 →W3 ↓W4)")
        print("           Homes to nearest: 0°, 120°, or 240°")
        print("  Y: TRANSFORM Wheel 1 steering - toggle OPEN (90°) ↔ CLOSED (0°)")
        print("  X: TRANSFORM Wheel 2 steering - toggle OPEN (90°) ↔ CLOSED (0°)")
        print("  B: TRANSFORM Wheel 3 steering - toggle OPEN (90°) ↔ CLOSED (0°)")
        print("  A: TRANSFORM Wheel 4 steering - toggle OPEN (90°) ↔ CLOSED (0°)")
        print("\nMOTOR FUNCTIONS:")
        print("  DRIVE: Speed control + positioning angle (homes to 0°/120°/240°)")
        print("  STEERING: Transform between OPEN (90°) and CLOSED (0°)")
        print("=" * 60)
        
        while running:
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                elif event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE:
                    running = False
            
            self.rov.update()
            
            # Draw
            self.screen.fill((20, 20, 20))
            
            # Title
            title = self.font.render("ROV Swerve Drive System", True, (0, 200, 255))
            self.screen.blit(title, (280, 20))
            
            subtitle = self.tiny_font.render("Drive Motor: Speed + Angle | Steering Motor: Transform (OPEN/CLOSED)", True, (150, 150, 150))
            self.screen.blit(subtitle, (300, 55))
            
            # Wheels
            self.draw_wheel(150, 170, self.rov.wheels[0])  # W1
            self.draw_wheel(150, 400, self.rov.wheels[1])  # W2
            self.draw_wheel(400, 170, self.rov.wheels[2])  # W3
            self.draw_wheel(400, 400, self.rov.wheels[3])  # W4
            
            # Controls
            self.draw_dpad(650, 200)
            self.draw_stick(700, 400, 'L')
            self.draw_stick(850, 400, 'R')
            self.draw_abxy_buttons(850, 200)
            
            # Legend
            self.draw_legend()
            
            pygame.display.flip()
            self.clock.tick(30)
        
        pygame.quit()
        print("✅ Stopped")

def main():
    gui = GUI()
    gui.run()

if __name__ == "__main__":
    main()