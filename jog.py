import time
import serial

with serial.Serial("COM8", 115200, timeout=1) as ser:
    time.sleep(2)
    ser.write(b"M1112\n")  # HOME
    time.sleep(3)
    ser.reset_input_buffer()
    print("Use: G91 | G0 X5 | G0 Y-5 | G0 Z-1 | M114 | G90 | q")
    while True:
        cmd = input("> ").strip()
        if cmd.lower() == "q":
            break
        if not cmd:
            continue
        ser.write((cmd + "\n").encode())
        time.sleep(0.3)
        while ser.in_waiting:
            print(ser.readline().decode(errors="ignore").strip())
