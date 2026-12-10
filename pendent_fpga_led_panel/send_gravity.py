import serial
import time

PORT = "COM3"
BAUD = 115200

HELP = """\
PENDENT gravity sender.

Send 3-byte packets:  A5  XX  YY   (signed 8-bit X and Y)

Commands:
  X Y        set gravity (e.g.  0 -60   = level,  -40 -60 = tilt left)
  level      0 -60
  left       -40 -60
  right      40 -60
  up         0 60
  shake      random jitter for a second
  q / quit   exit
"""

try:
    ser = serial.Serial(PORT, BAUD, timeout=1)
    time.sleep(0.2)
    print(f"Connected to PENDENT FPGA on {PORT} @ {BAUD}.")
    print(HELP)

    while True:
        value = input("> ").strip().lower()

        if value in ("q", "quit", "exit"):
            break

        if value == "level":
            x, y = 0, -60
        elif value == "left":
            x, y = -40, -60
        elif value == "right":
            x, y = 40, -60
        elif value == "up":
            x, y = 0, 60
        elif value == "shake":
            import random
            for _ in range(20):
                x = random.randint(-127, 127)
                y = random.randint(-127, 127)
                ser.write(bytes([0xA5, x & 0xFF, y & 0xFF]))
                time.sleep(0.05)
            print("shook it")
            continue
        else:
            try:
                x, y = map(int, value.split())
            except ValueError:
                print("Enter two numbers, e.g.  0 -60")
                continue

        if not (-128 <= x <= 127 and -128 <= y <= 127):
            print("Values must be between -127 and 127")
            continue

        packet = bytes([0xA5, x & 0xFF, y & 0xFF])
        ser.write(packet)
        print(f"Sent: {packet.hex(' ').upper()}   (X={x}, Y={y})")

    ser.close()

except serial.SerialException as e:
    print("Serial error:", e)
    print(f"Is the board connected and showing as {PORT}?")
