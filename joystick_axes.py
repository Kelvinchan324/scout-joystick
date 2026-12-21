"""Two-axis STS3215 controller. Adapted from the local YOLO tracker workshop
gimbal controller and midpoint routine. Uses the existing Waveshare Bus API.
"""
from dataclasses import dataclass
from pathlib import Path
import json, time
from joystick import packet

ROOT=Path(__file__).resolve().parent
PROFILE=ROOT/'joystick_calibration.json'
PENDING=ROOT/'midpoint_pending.json'

@dataclass(frozen=True)
class Axis:
    name:str
    servo_id:int
    positive:str
    negative:str
    home:str

    def limits(self,zero,travel,hardware):
        lo,hi=hardware
        left,right=(-34,34) if travel is None else tuple(int(x*.9) for x in travel[1:])
        return max(left,lo-zero),min(right,hi-zero)

    def advance(self,pos,zero,bounds,key,step=6):
        lo,hi=bounds
        if key==self.home:
            return pos+max(-step,min(step,zero-pos))
        if key not in (self.positive,self.negative):
            raise ValueError('Invalid direction')
        return max(zero+lo,min(zero+hi,pos+(step if key==self.positive else -step)))

AXES={1:Axis('Pitch',1,'w','s','p'),2:Axis('Roll',2,'d','a','r')}
KEYS={k:i for i,a in AXES.items() for k in (a.positive,a.negative,a.home)}

def stationary(bus,i):
    readings=[]
    for _ in range(5):
        if (bus.read(i,33)!=0 or bus.read(i,40)!=0 or bus.read(i,66)
                or not 50<=bus.read(i,62)<=84):
            raise RuntimeError(f'ID {i} requires mode 0, torque off, valid supply and no motion')
        readings.append(bus.read(i,56,2))
        time.sleep(.08)
    if max(readings)>4095 or max(readings)-min(readings)>3:
        raise RuntimeError(f'ID {i} unstable or outside single turn: {readings}')
    return readings[-1]

def midpoint(bus,port,confirm=input):
    if PENDING.exists():
        raise RuntimeError('Incomplete calibration. Inspect the pending record before proceeding.')
    profile=json.loads(PROFILE.read_text())
    if profile['port']!=port:raise RuntimeError('Calibration port mismatch')
    before={}
    for i,a in AXES.items():
        pos=stationary(bus,i)
        z,left,right=profile['axes'][str(i)]
        low,high=bus.read(i,9,2),bus.read(i,11,2)
        if abs(pos-z)>12 or not low<=2048+left<2048<2048+right<=high:
            raise RuntimeError(f'{a.name} must be near saved neutral {z} and fit the configured limits')
        before[i]=dict(pos=pos,offset=bus.read(i,31,2),lock=bus.read(i,55))
        print(a.name,before[i])
    print('Persistent change to BOTH servo offsets. Isolate drive power, support linkage, keep clear and maintain servo power.')
    if confirm('Type CENTER BOTH to set current neutral to 2048: ')!='CENTER BOTH':
        return
    backup=ROOT/f'joystick_before_{time.time_ns()}.json'
    record=json.dumps(dict(profile=profile,registers=before),indent=2)
    backup.write_text(record)
    PENDING.write_text(record)
    print('Backup',backup)
    for i in AXES:
        try:
            bus.write(i,55,bytes([0]))
            if abs(stationary(bus,i)-before[i]['pos'])>3:
                raise RuntimeError('Pose changed')
            # One-shot command clears itself. Never retry or expect an echo of 128.
            msg=packet(254,131,40,1,i,128)
            if bus.port.write(msg)!=len(msg):raise IOError('Short command')
            time.sleep(1)
        finally:
            try:
                bus.write(i,40,bytes([0]))
            finally:
                bus.write(i,55,bytes([1]))
        pos=stationary(bus,i)
        offset=bus.read(i,31,2)
        print(f'ID {i} now at {pos}, offset register {offset}')
        if abs(pos-2048)>3 or (abs(before[i]['pos']-2048)>6 and offset==before[i]['offset']):
            raise RuntimeError('Midpoint not verified. Do not repeat blindly.')
    for i in AXES:
        z=stationary(bus,i)
        if abs(z-2048)>3:raise RuntimeError('Neutral moved during verification')
        profile['axes'][str(i)][0]=z
    tmp=PROFILE.with_suffix('.new')
    tmp.write_text(json.dumps(profile,indent=2))
    tmp.replace(PROFILE)
    PENDING.unlink()
    print('Midpoints verified. Power cycle, check readings and manually recalibrate before jogging.')
