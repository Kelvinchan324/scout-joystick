"""STS3215 C046 bench test. Python 3 + pyserial. USB jumper B.
Disconnect wheelchair drive power. Keep hands clear and servo power cutoff
within reach. Torque release can allow spring motion. USB loss may leave
torque ON. Never use this script to drive an occupied or powered chair.

python joystick.py                         # list ports
python joystick.py COM5                    # read only
python joystick.py COM5 --bench --pitch 1  # one degree then return
python joystick.py /dev/ttyUSB0 --bench --roll -1
Angles are shaft degrees relative to manually centered startup position.
"""
import argparse
import struct
import time
import math
import serial
from serial.tools.list_ports import comports

AXES = {1: "pitch", 2: "roll"}

def packet(i, op, *params):
    body = bytes([i, len(params)+2, op, *params])
    return b'\xff\xff' + body + bytes([~sum(body) & 255])

class Bus:
    def __init__(self, port):
        self.port = port

    def read(self, i, address, size=1):
        p = self.port
        p.reset_input_buffer()
        p.write(packet(i, 2, address, size))
        r = p.read(size+6)
        if (len(r) != size+6 or r[:4] != bytes([255,255,i,size+2])
                or sum(r[2:]) % 256 != 255):
            raise IOError(f"ID {i} missing or corrupt reply at register {address}: {r.hex()}")
        if r[4]:
            raise IOError(f"ID {i} error flags {r[4]:#04x}")
        return int.from_bytes(r[5:-1], 'little')

    def write(self, i, address, data):
        # Broadcast SYNC_WRITE with one recipient avoids optional write replies.
        self.port.write(packet(254, 131, address, len(data), i, *data))
        time.sleep(.012)
        if self.read(i,address,len(data)) != int.from_bytes(data,'little'):
            raise IOError(f"ID {i} register {address} write verification failed")

    def goal(self, i, pos):
        # ACC, goal position, time, speed (100 encoder counts/s)
        self.write(i, 41, struct.pack('<BHHH', 5, pos, 0, 100))

def move(bus, args):
    centers, targets = {}, {}
    for i, name in AXES.items():
        angle = getattr(args,name)
        if not math.isfinite(angle) or abs(angle)>3:
            raise ValueError("Bench limit is +/-3 shaft degrees")
        mode, torque = bus.read(i,33), bus.read(i,40)
        pos = bus.read(i,56,2)
        volts = bus.read(i,62)/10
        print(f"{name} ID {i}: {pos} ticks, {volts:.1f} V, mode {mode}, torque {torque}")
        if angle:
            if not args.bench or mode or torque or not 5 <= volts <= 8.4:
                raise ValueError("Need --bench, position mode 0, torque OFF and 5-8.4 V")
            target = pos + round(angle*4096/360)
            low, high = bus.read(i,9,2), bus.read(i,11,2)
            if not 0 <= low <= min(pos,target) <= max(pos,target) <= high <= 4095:
                raise ValueError("Outside servo limits or crossing encoder wrap")
            centers[i], targets[i] = pos, target
    if not targets:
        return
    print("Drive power must be disconnected. Center manually BEFORE starting.")
    if input("Keep clear. Type BENCH to run one cycle: ") != "BENCH":
        return
    armed = []
    try:
        for i, pos in centers.items():
            if abs(bus.read(i,56,2)-pos)>2 or bus.read(i,40):
                raise IOError("Startup position or torque changed. Restart.")
            armed.append(i)
            bus.goal(i,pos)
            bus.write(i,40,b'\x01')
        for phase, goals in (("out", targets), ("return", centers)):
            samples = {i: [] for i in goals}
            for i, goal in goals.items():
                bus.goal(i,goal)
            deadline = time.monotonic()+1.2
            stable = 0
            while time.monotonic()<deadline:
                errors = []
                for i, goal in goals.items():
                    actual = bus.read(i,56,2)
                    if abs(actual-centers[i])>45 or bus.read(i,40)!=1:
                        raise IOError(f"ID {i} unexpected motion or torque loss")
                    errors.append(abs(actual-goal))
                    samples[i].append(actual)
                stable = stable+1 if max(errors)<=4 else 0
                if stable>=4:
                    break
                time.sleep(.04)
            else:
                details = " | ".join(
                    f"{AXES[i]} start={centers[i]} goal={goals[i]} "
                    f"actual={values} final error={goals[i]-values[-1]} ticks"
                    for i, values in samples.items())
                raise IOError(f"{phase} timeout (need 4 consecutive readings within 4 ticks). {details}")
            print("Reached", goals, "within 4 ticks")
    finally:
        failed = []
        for i in armed:
            try:
                bus.write(i,40,b'\x00')
            except (Exception, KeyboardInterrupt):
                failed.append(i)
        if failed:
            raise IOError(f"CUT SERVO POWER. Torque release unconfirmed on {failed}")
        if armed:
            print("Torque OFF verified", armed)

def main():
    parser = argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("port",nargs="?")
    parser.add_argument("--bench",action="store_true")
    for name in AXES.values():
        parser.add_argument("--"+name,type=float,default=0)
    args = parser.parse_args()
    if not args.port:
        print(*(list(comports()) or ["No ports found. Check USB cable and driver."]),sep="\n")
        return
    with serial.Serial(args.port,1000000,timeout=.1,write_timeout=.1) as port:
        move(Bus(port),args)

if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, KeyboardInterrupt, EOFError) as exc:
        raise SystemExit(f"Stopped: {exc}. Isolate servo power if torque is uncertain.")
