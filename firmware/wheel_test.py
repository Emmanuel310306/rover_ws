#!/usr/bin/env python3
"""
wheel_test.py - test every motor direction WITHOUT ROS and without typing in the Serial Monitor.
Uses the normal rover_base.ino firmware (no other upload needed).

    python3 ~/rover_ws/firmware/wheel_test.py              # wheels in the air, battery ON
    python3 ~/rover_ws/firmware/wheel_test.py --power 200  # stronger (e.g. spin test on the floor)

Close the Arduino IDE Serial Monitor and stop any ROS launch first (one program per USB port).

For each step it drives the motors for a few seconds (open loop, "P" command, re-sent so the
Arduino's 0.5 s safety stop does not cut in), then shows how far each ENCODER counted.
Watch ALL 4 wheels during each step. Ctrl+C stops the motors at once.
"""
import argparse
import sys
import time

try:
    import serial
except ImportError:
    sys.exit('python3-serial missing:  sudo apt install python3-serial')

STEPS = [
    ('FORWARD',            +1, +1, 'ALL 4 wheels turn FORWARD'),
    ('BACKWARD',           -1, -1, 'ALL 4 wheels turn BACKWARD'),
    ('SPIN LEFT on spot',  -1, +1, 'LEFT wheels BACKWARD, RIGHT wheels FORWARD'),
    ('SPIN RIGHT on spot', +1, -1, 'LEFT wheels FORWARD, RIGHT wheels BACKWARD'),
]


def read_ticks(ser, last):
    """Read all waiting lines, return the newest (left, right) encoder counts."""
    while ser.in_waiting:
        line = ser.readline().decode(errors='ignore').strip()
        p = line.split()
        if len(p) >= 3 and p[0] == 'E':
            try:
                last = (int(p[1]), int(p[2]))
            except ValueError:
                pass
    return last


def drive(ser, left, right, seconds, last):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        ser.write(f'P {left} {right}\n'.encode())       # re-send: Arduino stops after 0.5 s silence
        time.sleep(0.1)
        last = read_ticks(ser, last)
    ser.write(b'S\n')
    time.sleep(0.6)                                      # let the wheels stop
    return read_ticks(ser, last)


def word(d):
    if abs(d) < 50:
        return 'did NOT turn'
    return 'FORWARD' if d > 0 else 'BACKWARD'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', default='/dev/ttyACM0')
    ap.add_argument('--power', type=int, default=120, help='motor power 0-255 (default 120)')
    ap.add_argument('--seconds', type=float, default=3.0, help='drive time per step')
    ap.add_argument('--no-wait', action='store_true', help='do not wait for Enter between steps')
    a = ap.parse_args()
    pw = max(0, min(255, a.power))

    try:
        ser = serial.Serial(a.port, 115200, timeout=0.2)
    except Exception as e:
        hint = ('\n -> close the Arduino Serial Monitor / stop the ROS launch' if 'busy' in str(e).lower()
                else '\n -> is the Arduino plugged in?  ls /dev/ttyACM*')
        sys.exit(f'Cannot open {a.port}: {e}{hint}')
    print(f'Connected to {a.port}. Waiting for the Arduino to start ...')
    time.sleep(2.5)                                      # the Mega resets when the port opens
    ser.reset_input_buffer()
    ser.write(b'R\n')                                   # encoder counts -> 0
    time.sleep(0.3)
    last = read_ticks(ser, (0, 0))

    results = []
    try:
        for i, (name, l, r, expect) in enumerate(STEPS, 1):
            print(f'\n--- STEP {i}/{len(STEPS)}: {name}  (P {l * pw} {r * pw}, {a.seconds:.0f} s)')
            print(f'    EXPECTED: {expect}')
            if not a.no_wait:
                input('    Wheels in the air, battery ON. Press ENTER to start (Ctrl+C = quit) ')
            before = last
            last = drive(ser, l * pw, r * pw, a.seconds, last)
            dl, dr = last[0] - before[0], last[1] - before[1]
            ok = (abs(dl) >= 50 and (dl > 0) == (l > 0)) and (abs(dr) >= 50 and (dr > 0) == (r > 0))
            print(f'    encoders: LEFT {dl:+6d} ({word(dl)})   RIGHT {dr:+6d} ({word(dr)})'
                  f'   -> {"OK" if ok else "CHECK"}')
            results.append((name, dl, dr, ok))
    except KeyboardInterrupt:
        print('\nStopped by you.')
    finally:
        ser.write(b'S\n')
        time.sleep(0.1)
        ser.close()

    print('\n================ RESULT ================')
    for name, dl, dr, ok in results:
        print(f' {name:20s} LEFT {dl:+6d}  RIGHT {dr:+6d}  {"OK" if ok else "<-- CHECK"}')
    print("""
What you SAW tells you more than the numbers (the encoders sit only on the FRONT wheels):
 * a BACK wheel turns the other way than the front wheel of the same side
       -> battery OFF, swap THAT back motor's two wires at its BTS7960 M+/M-
 * a wheel did not turn at all -> check its wires / screw terminals
 * encoders say 'did NOT turn' but the wheel turned -> check the encoder wires (pins 2,3 / 18,19)
 * all correct in the air but the rover will not spin on the floor -> run again on the floor
   with --power 200 (power / grip problem)
""")


if __name__ == '__main__':
    main()
