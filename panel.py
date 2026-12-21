"""Local bench console. Run python panel.py COM6 or python panel.py demo."""
import math, json, secrets, sys, threading, time, webbrowser
from pathlib import Path
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from position_pid import PositionPID
from joystick import Bus, serial, packet
from joystick_axes import AXES, KEYS, PENDING, midpoint

class Demo:
    def __init__(self):
        self.mem = {i:{56:2048,40:0,48:1000,16:1000} for i in (1,2)}
    def read(self,i,a,size=1):
        return self.mem[i].get(a,{33:0,9:0,11:4095,62:74}.get(a))
    def write(self,i,a,d):
        self.mem[i][a]=int.from_bytes(d,'little')
    def goal(self,i,p):
        if self.mem[i][40]:
            self.mem[i][56]=p

class Interlock(Exception): pass

BUILD='9.7'
SETUP_DRIFT=8  # about 0.70 shaft degrees, independent of the commanded travel

def signed_position(raw):
    return -(raw & 32767) if raw & 32768 else raw

def delta(p,z):
    return (p-z+2048)%4096-2048

class Controller:
    def __init__(self,port):
        self.port=port
        self.bus=None
        self.data={}
        self.sample_ms=0
        self.restore_caps={}
        self.cap=10
        self.ceiling={}
        if port=='demo':
            self.cal={1:[2048,-303,266],2:[2048,-748,748]}
        self.limits={}
        self.center={}
        self.draft=None
        if port=="demo":self.center={1:2048,2:2048}
        else:self.cal={}
        self.file=Path(__file__).with_name('joystick_calibration.json')
        if port!='demo' and self.file.exists():
            saved=json.loads(self.file.read_text())
            if saved['port']==port:
                self.cal={int(k):v for k,v in saved['axes'].items()}
                self.center={i:v[0] for i,v in self.cal.items()}
        self.active=None
        self.hold=None
        self.stream=None
        self.direct=False
        self.ticket=None
        self.until=0
        self.note='Connecting'
        self.lock=threading.Lock()
        self.blocked=False
        self.live=False
    def release(self,note):
        self.hold=None
        self.stream=None
        self.direct=False
        self.ticket=None
        self.until=0
        self.note=note
        if self.active:
            errors=[]
            for i in ((1,2) if self.active==3 else (self.active,)):
                try:self.bus.write(i,40,bytes([0]))
                except Exception as e:errors.append(str(e))
            if errors:raise IOError(' / '.join(errors))
            self.active=None
        for i,v in list(self.restore_caps.items()):
            self.bus.write(i,48,v.to_bytes(2,'little'))
            del self.restore_caps[i]
    def fault(self,e):
        if not isinstance(e,Interlock):self.live=False
        self.draft=None
        self.blocked=True
        try:
            self.release(str(e))
        except Exception:
            self.live=False
            self.note='CUT SERVO POWER. Torque release unconfirmed. '+str(e)
    def sample(self):
        b=self.bus
        rows={}
        for i in (1,2):
            if isinstance(b,Demo):
                raw=b.read(i,56,2)
                t=b.read(i,40)
                limit=b.read(i,48,2)
                v,temp,load,current=7.4,26,t*limit//2,t*limit//8
            else:
                # One contiguous read for position, load, voltage, temperature and current.
                frame=b.read(i,56,15).to_bytes(15,'little')
                raw=int.from_bytes(frame[:2],'little')
                load=int.from_bytes(frame[4:6],'little')
                current=int.from_bytes(frame[13:15],'little')
                temp,v=frame[7],frame[6]/10
                t=b.read(i,40)
                limit=b.read(i,48,2)
            p=signed_position(raw)
            load=(load&1023)*(-1 if load&1024 else 1)
            rows[i]=dict(p=p,v=v,t=t,load=load,current=current,temp=temp,limit=limit)
            if (self.active==3 and limit!=self.pair_caps[i]) or (self.active==i and limit!=self.applied):
                raise Interlock(f'ID {i} torque limit changed. Check supply and controller.')
            if self.until:
                self.check(i,rows[i],int(self.active in (i,3)))
        self.sample_ms=time.time_ns()//1000000
        self.data=rows
        self.live=True
        if self.draft is not None:
            for i,r in rows.items():
                if r['t'] or not 5<=r['v']<=8.4:
                    self.draft=None
                    self.note='Calibration cancelled. Check torque and voltage.'
                    return
                if self.draft:
                    a=self.draft[i]
                    d=delta(r['p'],a[0])
                    a[1]=min(a[1],d)
                    a[2]=max(a[2],d)
    def bounds(self,i):
        return AXES[i].limits(self.center[i],self.cal.get(i),self.limits.get(i,(0,4095)))

    def inside(self,i,d):
        lo,hi=self.bounds(i)
        return lo<=d<=hi

    def next_goal(self,i,pos,key):
        return AXES[i].advance(pos,self.center[i],self.bounds(i),key)

    def limit_note(self,i,goal):
        cause='Servo register limit' if goal in self.limits[i] else 'Calibrated margin' if i in self.cal else 'Uncalibrated cap'
        return f'{cause} at ID {i}, target {goal-self.center[i]:+d} ticks from zero. Torque off.'

    def calibrate(self,cmd):
        self.sample()
        if any(r['t'] or not 5<=r['v']<=8.4 for r in self.data.values()):
            self.note='Calibration requires both torques OFF and valid voltage.'
            return
        if cmd=='cal':
            self.draft={}
            self.note='Centre both axes, then capture zero.'
        elif self.draft is None:return
        elif cmd=='zero':
            self.draft={i:[r['p'],0,0] for i,r in self.data.items()}
            self.note='Sweep each axis slowly both ways. Return to centre before saving.'
        elif cmd=='cancel':
            self.draft=None
            self.note='Calibration discarded.'
        elif cmd=='save' and self.draft:
            for i,(z,lo,hi) in self.draft.items():
                if lo>-5 or hi<5 or hi-lo>=2048:
                    self.note=f'ID {i} needs both directions and total travel under 180 degrees. Recapture zero if needed.'
                    return
                if abs(delta(self.data[i]['p'],z))>min(12,-lo,hi):
                    self.note=f'Return ID {i} closer to zero before saving.'
                    return
            if self.port!='demo':
                tmp=self.file.with_suffix('.tmp')
                tmp.write_text(json.dumps(dict(port=self.port,axes=self.draft),indent=2))
                tmp.replace(self.file)
            self.cal=self.draft
            self.center={i:a[0] for i,a in self.cal.items()}
            self.draft=None
            self.note='Calibration applied. Read only.'

    def check(self,i,row,expected=0):
        axis='Pitch' if i==1 else 'Roll'
        p,v,t=row['p'],row['v'],row['t']
        if not 5<=v<=8.4:
            raise Interlock(f'{axis} ID {i} measured {v} V outside 5-8.4 V.')
        if t!=expected:
            raise Interlock(f'{axis} ID {i} torque register {t}, expected {expected}.')
        if i in self.center:
            z=self.center[i]
            d=delta(p,z)
            _,low,high=self.cal.get(i,(z,-34,34))
            if abs(p-z)>2048 and not 0<=p<=4095:
                raise Interlock(f'{axis} ID {i} invalid single-turn reading {p}.')
            if not low<=d<=high:
                raise Interlock(f'{axis} ID {i} is {d:+d} ticks from neutral {z}. Measured travel is {low} to {high}.')
    def start_goal(self,i,p):
        low,high=self.bounds(i)
        z=self.center[i]
        if not z+low<=p<=z+high:
            name=AXES[i].name
            return None, (f'{name} ID {i} is {delta(p,z):+d} ticks from neutral. '
                f'Encoder {p} cannot be used as a hold target ({z+low} to {z+high}). '
                'With torque off, move slightly toward neutral and enable again.')
        return p,None

    def prepare_pair(self,deadline):
        # Check settling before writing any goal. Refresh each target at the latest pose.
        start={i:r['p'] for i,r in self.data.items()}
        self.pair_caps={}
        self.commanded={}
        for i in (1,2):
            _,error=self.start_goal(i,start[i])
            if error:
                self.release(error)
                return False
            cap=self.maxima[i] if self.cap==100 else min(self.cap*10,self.ceiling[i])
            self.restore_caps[i]=self.data[i]['limit']
            self.pair_caps[i]=cap
            self.bus.write(i,48,cap.to_bytes(2,'little'))
        # A goal write can leave torque on even before an explicit enable.
        # Own both axes before that first write so every abort attempts both releases.
        self.active=3
        for i in (1,2):
            p=signed_position(self.bus.read(i,56,2))
            goal,error=self.start_goal(i,p)
            drift=abs(p-start[i])
            if error or drift>SETUP_DRIFT:
                self.release(error or f'ID {i} shifted {drift} ticks before enable. Let the springs settle.')
                return False
            if self.bus.read(i,40)!=0:
                self.release(f'ID {i} torque was already on before its goal write. Both axes released.')
                return False
            if time.monotonic()>=deadline:
                self.release('Setup timeout. Both axes released.')
                return False
            self.commanded[i]=goal
            self.bus.goal(i,goal)
        for i in (1,2):
            p=signed_position(self.bus.read(i,56,2))
            drift=abs(p-self.commanded[i])
            if drift>SETUP_DRIFT or abs(p-start[i])>SETUP_DRIFT:
                self.release(f'ID {i} shifted {max(drift,abs(p-start[i]))} ticks during enable. Both axes released.')
                return False
            torque=self.bus.read(i,40)
            if torque not in (0,1) or self.bus.read(i,48,2)!=self.pair_caps[i]:
                raise Interlock(f'ID {i} unexpected torque state or cap during enable.')
            if time.monotonic()>=deadline:
                self.release('Setup timeout. Both axes released.')
                return False
            if not torque:self.bus.write(i,40,bytes([1]))
        self.sample()
        self.settled=0
        self.progress={}
        self.pid={i:PositionPID() for i in (1,2)}
        self.sent=self.commanded.copy()
        self.velocity=0.
        self.carry=0.
        self.heading=None
        self.speed_pct=25
        self.last_step=time.monotonic()
        self.clipped=[]
        self.desired=self.commanded.copy()
        return True
    def tick(self):
        if self.blocked:
            if self.live and not self.active:self.sample()
            return
        if not self.bus:
            self.bus=Demo() if self.port=='demo' else Bus(serial.Serial(
                self.port,1000000,timeout=.08,write_timeout=.08))
            self.note='Read only'
        now=time.monotonic()
        if self.active and now>=self.end:
            i=self.active
            self.release('Command timeout. Both axes released.' if i==3 else f'ID {i} target {self.target} / last powered reading {self.data[i]["p"]}. Torque released.')
        elif self.until and now>=self.until:
            self.release('Arm expired')
        self.sample()
    def step_size(self,now,dist):
        # Encoder ticks/s. Accelerate from rest, brake as the target approaches.
        dt=max(0,min(.10,now-self.last_step))
        self.last_step=now
        if not dist:
            self.velocity=0.
            return 2
        # YOLO tracker blends 30% per frame. Scale by elapsed time and
        # preserve fractional ticks so slow motion does not round up every cycle.
        alpha=1-.7**(dt/.033)
        speed=min(self.speed_pct*3.6,dist*alpha/max(dt,.001))
        self.velocity=min(speed,self.velocity+1400*dt)
        budget=self.carry+self.velocity*dt
        self.carry=budget-int(budget)
        return min(20,int(budget))

    def vector(self,cmd,internal=False):
        parts=cmd.split('/')
        if (len(parts) not in (5,6) or parts[1]!=self.ticket or self.blocked or not self.live
                or self.active not in (None,3) or self.draft is not None):return
        now=time.monotonic()
        if now>=self.until or (self.active and now>=self.end):
            self.release('Command expired.')
            return
        mode=parts[2]
        if mode not in ('point','keys','lock'):raise Interlock('Invalid control mode')
        if mode=='lock' and self.active and self.hold!='lock' and not self.direct:return
        if len(parts)==6:
            if parts[5] not in {str(i) for i in range(5,101,5)}:raise Interlock('Invalid speed percentage')
            self.speed_pct=int(parts[5])
        x,y=map(float,parts[3:5])
        if not math.hypot(x,y)<=1.00001:raise Interlock('Outside control circle')
        self.sample()
        target={}
        clipped=[]
        for i,value in ((1,y),(2,x)):
            lo,hi=self.bounds(i)
            _,bottom,top=self.cal.get(i,(0,-34,34))
            requested=round(value*(top if value>=0 else -bottom))
            offset=max(lo,min(hi,requested))
            if offset!=requested:
                clipped.append(f'{AXES[i].name} limited to {offset/(top if offset>=0 else -bottom):+.0%}')
            target[i]=self.center[i]+offset
            if not self.limits[i][0]<=target[i]<=self.limits[i][1]:raise Interlock('Outside servo limits')
        if not self.active:
            if not self.prepare_pair(min(self.until,now+.35)):return
        if time.monotonic()>=min(self.until,now+.35):
            self.release('Control timeout.')
            return
        if not internal:
            if self.direct:self.until=time.monotonic()+1
            self.end=min(self.until,now+.35)
            self.stream=cmd if self.direct and len(parts)==6 else None
        if time.monotonic()>=self.end:
            self.release('Command timeout. Both axes released.')
            return
        # Hold the programmed goal, never overwrite it with a spring-deflected reading.
        if mode=='lock':target=self.commanded.copy()
        if mode!='lock':self.clipped=clipped
        if target!=self.desired:
            self.settled=0
            for i in (1,2):
                if target[i]!=self.desired[i]:self.pid[i].reset()
        self.desired=target.copy()
        errors={i:target[i]-self.data[i]['p'] for i in (1,2)}
        lag={i:self.commanded[i]-self.data[i]['p'] for i in (1,2)}
        detail=f"Pitch {errors[1]:+d}, roll {errors[2]:+d} ticks remaining."
        if self.clipped:detail=' / '.join(self.clipped)+'. '+detail
        # Keep a bounded lead. Detect sustained lack of progress per axis,
        # independently of the browser frame rate or progress on the other axis.
        waiting=False
        for i in (1,2):
            if abs(lag[i])<24 or abs(errors[i])<24 or lag[i]*errors[i]<=0:
                self.progress.pop(i,None)
                continue
            old,stamp=self.progress.setdefault(i,(self.data[i]['p'],now))
            if (self.data[i]['p']-old)*(1 if errors[i]>0 else -1)>=3:
                self.progress[i]=(self.data[i]['p'],now)
            elif now-stamp>=2.0:
                self.release(f'ID {i} stalled for 2 seconds. Both axes released. '+detail)
                return
            if (target[i]-self.commanded[i])*lag[i]>0:waiting=True
        if waiting:
            self.velocity=0.
            self.hold=None
            self.note='Waiting for encoder movement. '+detail
            return
        self.hold=None
        dist=max(abs(target[i]-self.commanded[i]) for i in (1,2))
        heading=tuple(target[i]-self.commanded[i] for i in (1,2))
        if self.heading and sum(a*b for a,b in zip(heading,self.heading))<0:
            self.velocity=self.carry=0.
        self.heading=heading
        step=self.step_size(now,dist) if len(parts)==6 else 6
        output={}
        for i in (1,2):
            if dist:
                self.pid[i].reset()
                self.commanded[i]+=round((target[i]-self.commanded[i])*min(1,step/dist))
                goal=self.commanded[i]
            else:
                lo,hi=self.bounds(i)
                goal=self.pid[i].update(target[i],self.data[i]['p'],now,
                                        self.center[i]+lo,self.center[i]+hi)
            output[i]=self.sent[i]+max(-step,min(step,goal-self.sent[i]))
        if output!=self.sent:
            if isinstance(self.bus,Demo):
                for i,v in output.items():self.bus.goal(i,v)
            else:
                params=[]
                # Registers 42-47: position, running time and speed. Zero speed is unlimited.
                speed=max(1,round(self.speed_pct*3.6))
                for i,v in output.items():
                    params.extend([i,v&255,v>>8,0,0,speed&255,speed>>8])
                msg=packet(254,131,42,6,*params)
                if self.bus.port.write(msg)!=len(msg):raise IOError('Incomplete position command')
            self.sent=output
        if dist:
            self.settled=0
            self.note='Moving. '+detail
            return
        close=all(abs(e)<=2 for e in errors.values())
        self.settled=self.settled+1 if close else 0
        if self.settled>=4 and mode=='point' and not self.direct:
            self.release('Single test complete. Torque off.')
            return
        if mode=='lock' or (mode=='point' and self.settled>=4):
            self.hold='lock'
        self.note=('Holding target. ' if close else 'Maintaining target. PID correcting. ')+detail

    def command(self,cmd):
        if cmd=='midpoint/CENTER-BOTH':
            if self.active or self.ticket or self.blocked or not self.live or self.draft is not None:return
            self.sample()
            if any(row['t'] for row in self.data.values()):
                self.note='Disable torque first.'
                return
            if not self.cal:
                self.note='Capture neutral and travel first.'
                return
            if isinstance(self.bus,Demo):
                for i in self.cal:
                    self.cal[i][0]=2048
                    self.bus.mem[i][56]=2048
            else:
                midpoint(self.bus,self.port,lambda prompt:'CENTER BOTH')
                profile=json.loads(self.file.read_text())
                self.cal={int(k):v for k,v in profile['axes'].items()}
            self.limits={}
            self.center={i:v[0] for i,v in self.cal.items()}
            self.sample()
            self.note='Midpoints verified. Power cycle, reconnect and check manual travel before enabling torque.'
            return
        if cmd.startswith('power/'):
            cap=cmd[6:]
            if cap not in ('max','5','10','15','20','25') or self.active or self.ticket:return
            self.command('arm/'+('max-confirmed' if cap=='max' else cap))
            if self.ticket:
                self.direct=True
                self.command('enable/'+self.ticket)
            return
        if cmd.startswith('idle/') and self.direct and cmd[5:]==self.ticket:
            self.vector('xy/'+self.ticket+'/lock/0/0')
            return
        if cmd=='disable':
            if self.bus is None:
                self.note='Cannot verify torque off. Isolate servo power.'
                return
            self.active=3
            self.release('Both motors disabled.' if not self.blocked else self.note)
            self.sample()
            return
        if cmd.startswith('enable/') and cmd[7:]==self.ticket and not self.active:
            self.vector('xy/'+self.ticket+'/lock/0/0')
            if self.active:self.sample()
            return
        if cmd.startswith('keep/') and cmd[5:]==self.ticket and self.hold=='lock':
            self.vector('xy/'+self.ticket+'/lock/0/0')
            return
        if cmd.startswith('xy/'):
            if '/lock/' not in cmd:return self.vector(cmd)
            return
        if cmd.startswith('hold/'):
            if self.active==3 or self.cap==100:return
            parts=cmd.split('/')
            if len(parts)!=3 or parts[2]!=self.ticket or parts[1] not in KEYS:return
            key=parts[1]
            now=time.monotonic()
            if self.active:
                if self.hold!=key:return
                if now>=min(self.end,self.until):
                    self.release('Hold expired')
                    return
                self.sample()
                i=self.active
                if time.monotonic()>=min(self.end,self.until):
                    self.release('Hold expired')
                    return
                if abs(self.target-self.data[i]['p'])>12:
                    self.release('Tracking error. Check linkage.')
                    return
                goal=self.next_goal(i,self.target,key)
                if goal==self.target:
                    if key in 'pr':
                        if abs(goal-self.data[i]['p'])<=4:
                            self.release('At zero. Torque off.')
                        else:
                            self.release('Zero target sent. Check measured position.')
                    else:
                        self.release(self.limit_note(i,goal))
                    return
                self.bus.goal(i,goal)
                self.target=goal
                self.end=min(self.until,now+.35)
                self.note=f'ID {i} moving to {goal}'
                return
            cmd=key
        elif cmd in KEYS:
            return
        if cmd=='stop':
            self.release('Disarmed' if not self.blocked else self.note)
            return
        if cmd=='retry' and self.blocked and not self.active:
            if self.live:
                self.sample()
                for i,row in self.data.items():self.check(i,row)
                self.blocked=False
                self.note='Cleared. Read only.'
                return
            if isinstance(self.bus,Bus):self.bus.port.close()
            self.bus=None
            self.blocked=False
            self.tick()
            return
        if not self.live or self.blocked or self.active:return
        if cmd in ('cal','zero','save','cancel') and not self.until:
            self.calibrate(cmd)
            return
        if self.draft is not None:return
        if cmd.startswith('arm/') and cmd[4:] in ('5','10','15','20','25','max-confirmed') and not self.until:
            self.cap=100 if cmd=='arm/max-confirmed' else int(cmd[4:])
            self.maxima={}
            if self.restore_caps:
                self.release('Restored previous limits. Enable torque again.')
                return
            if self.cap==100 and not self.cal:
                self.note='Calibrate before using Max.'
                return
            if self.port!='demo' and PENDING.exists():
                self.note='Midpoint unverified. Motion locked. Inspect midpoint_pending.json.'
                return
            self.sample()
            limits={}
            for i,row in self.data.items():
                if row['t']:
                    self.note=f'ID {i} already reports torque ON. Disable torque first.'
                    return
                self.check(i,row)
                lo=self.bus.read(i,9,2)
                hi=self.bus.read(i,11,2)
                if (row['t'] or self.bus.read(i,33) or not 5<=row['v']<=8.4
                    or not 0<=lo<=hi<=4095):
                    self.note='Check mode 0, torque off, voltage and encoder limits'
                    return
                maximum=self.bus.read(i,16,2)
                if not 0<row['limit']<=1000 or not 0<maximum<=1000:
                    self.note='Invalid torque limits. Motion disabled.'
                    return
                self.maxima[i]=maximum
                self.ceiling.setdefault(i,min(row['limit'],maximum))
                self.ceiling[i]=min(self.ceiling[i],maximum)
                limits[i]=(lo,hi)
            if not self.center:
                self.center={i:r['p'] for i,r in self.data.items()}
            self.limits=limits
            for i,row in self.data.items():
                if not limits[i][0]<=self.center[i]<=limits[i][1]:
                    self.note='Saved centre outside servo limits. Check calibration.'
                    return
                self.check(i,row)
                _,error=self.start_goal(i,row['p'])
                if error:
                    self.note=error
                    return
            self.until=time.monotonic()+20
            self.ticket=secrets.token_hex(12)
            self.note=f'Armed for 20 s. Pitch / roll ceilings {self.maxima[1]/10:g}% / {self.maxima[2]/10:g}%. Click a target or hold keys.'
        elif cmd in ('w','s','a','d','p','r') and self.until>time.monotonic():
            self.sample()
            i=KEYS[cmd]
            pos=self.data[i]['p']
            goal=self.next_goal(i,pos,cmd)
            if goal==pos:
                self.release('Already centred.' if cmd in 'pr' else self.limit_note(i,pos))
                return
            self.applied=min(self.cap*10,self.ceiling[i])
            self.bus.write(i,48,self.applied.to_bytes(2,'little'))
            _,error=self.start_goal(i,pos)
            if error:
                self.release(error)
                return
            self.active=i
            self.bus.goal(i,pos)
            if time.monotonic()>=self.until or abs(signed_position(self.bus.read(i,56,2))-pos)>SETUP_DRIFT:
                self.release('Expired or shaft moved. Try again.')
                return
            self.active=i
            self.target=goal
            self.bus.write(i,40,b'\x01')
            if self.bus.read(i,48,2)!=self.applied:
                raise Interlock('Torque limit verification failed')
            self.bus.goal(i,goal)
            self.hold=cmd
            self.end=min(self.until,time.monotonic()+.35)
            self.note=f'ID {i} moving to {goal}'
    def run(self):
        while True:
            with self.lock:
                try:
                    if self.stream and self.active==3:
                        # Never extend a browser lease from the server loop.
                        self.vector(self.stream,internal=True)
                    else:self.tick()
                except Exception as e:self.fault(e)
            time.sleep(.016 if self.stream else .06)
    def state(self):
        return dict(build=BUILD,direct=self.direct,sample_ms=self.sample_ms,bounds={i:self.bounds(i) for i in self.center} if self.draft is None else {},verified=bool(self.limits),ticket=self.ticket,port=self.port,rows=self.data,zero=({i:a[0] for i,a in self.draft.items()} if self.draft is not None else self.center),
                    ranges=self.cal if self.draft is None else self.draft,calibrating=self.draft is not None,note=self.note,
                    holding=self.hold=='lock',active=self.active,live=self.live,armed=self.until>time.monotonic(),
                    blocked=self.blocked)

host='127.0.0.1:8766'
token=secrets.token_hex(24)
class Handler(BaseHTTPRequestHandler):
    def log_message(self,*args):pass
    def respond(self,data,kind):
        self.send_response(200)
        self.send_header('Content-Type',kind)
        self.send_header('Cache-Control','no-store')
        self.send_header('X-Frame-Options','DENY')
        self.end_headers()
        self.wfile.write(data)
    def do_GET(self):
        if self.headers.get('Host')!=host:return self.send_error(404)
        if self.path in ('/assembly.bin','/view.js'):
            kind='application/javascript' if self.path.endswith('.js') else 'application/octet-stream'
            return self.respond(Path(__file__).with_name(self.path[1:]).read_bytes(),kind)
        if self.path!='/':return self.send_error(404)
        self.respond(Path(__file__).with_name('panel.html').read_bytes().replace(b'TOKEN_HERE',token.encode()),'text/html; charset=utf-8')
    def do_POST(self):
        if (self.headers.get('Host')!=host or self.headers.get('Origin')!='http://'+host
            or self.headers.get('X-Key')!=token):return self.send_error(403)
        with ctl.lock:
            try:ctl.command(self.path[1:])
            except Exception as e:ctl.fault(e)
            result=json.dumps(ctl.state()).encode()
        self.respond(result,'application/json')

if __name__=='__main__':
    ctl=Controller(sys.argv[1] if len(sys.argv)>1 else 'COM6')
    if '--midpoint' in sys.argv:
        if ctl.port.startswith('-') or ctl.port=='demo':
            raise SystemExit('Specify port first, e.g. python panel.py COM6 --midpoint')
        with serial.Serial(ctl.port,1000000,timeout=.1,write_timeout=.1) as port:
            midpoint(Bus(port),ctl.port)
        raise SystemExit
    try:
        server=ThreadingHTTPServer(('127.0.0.1',8766),Handler)
    except OSError as exc:
        raise SystemExit(f'Cannot start Joystick Lab {BUILD}: {exc}. Disable torque in the existing dashboard, close its Python server with Ctrl+C and start again.')
    with server:
        threading.Thread(target=ctl.run,daemon=True).start()
        print('Joystick Lab '+BUILD+'  http://'+host+'  '+ctl.port,flush=True)
        if '--quiet' not in sys.argv:webbrowser.open('http://'+host)
        try:server.serve_forever()
        except KeyboardInterrupt:pass
        finally:
            with ctl.lock:
                ctl.blocked=True
                ctl.release('Closing')

