import pygame
import time
pygame.init()
pygame.joystick.init()
j = pygame.joystick.Joystick(0)
j.init()
print("Axes:", j.get_numaxes(), "Buttons:", j.get_numbuttons(), "Hats:", j.get_numhats())
while True:
    pygame.event.pump()
    for i in range(j.get_numaxes()):
        print(f"axis {i} = {j.get_axis(i): .3f}", end=" | ")
    for b in range(j.get_numbuttons()):
        if j.get_button(b):
            print(f"\nbutton {b} pressed", end=" | ")
    try:
        hat = j.get_hat(0)
        print(" hat:", hat, end="")
    except:
        pass
    print()
    time.sleep(0.2)
