"""SCOUT research dashboard. No servo writes. ROS and GPIO are opt-in."""
import argparse
import math
import threading
import time
from pathlib import Path

import panel
from panel import Controller, Demo, Bus, serial, delta
from joystick_axes import PENDING

STOP = (0., 0.)
LINEAR, YAW = .10, .25
CLOCK = time.monotonic


def normalize(p, profile):
    zero, lo, hi = profile
    if not (-2048 < lo <= -32 and 32 <= hi < 2048 and hi-lo < 2048):
        raise ValueError('Repeat calibration with full travel')
    d = delta(p, zero)
    if not lo-10 <= d <= hi+10:
        raise ValueError('Outside calibrated travel')
    return max(-1., min(1., d / (hi if d >= 0 else -lo)))


def shape(a):
    return math.copysign(max(0., abs(a)-.08)/.92, a)


class Gate:
    def __init__(self):
        self.reset('Centre and enable')
        self.last = 0.

    def reset(self, note):
        self.enabled = self.running = False
        self.note = note
        self.output = STOP

    def step(self, now, x, y, held, valid, request=False):
        dt = now-self.last
        self.last = now
        neutral = max(abs(x), abs(y)) <= .08
        if not valid or not 0 < dt <= .15:
            self.reset('Waiting for fresh feedback')
        elif request and not self.enabled:
            if neutral and not held:
                self.enabled = True
                self.note = 'Hold physical switch at neutral'
            else:
                self.reset('Release switch and centre first')
        elif self.enabled:
            if self.running and not held:
                self.reset('Switch released')
            elif not self.running and not neutral:
                self.reset('Centre before pressing switch')
            elif held:
                self.running = True
                self.note = 'Drive requested'
                def ramp(old, target, rate):
                    if old*target < 0 or not target:
                        return 0.
                    return old + max(-rate*dt, min(rate*dt, target-old))
                self.output = (ramp(self.output[0], LINEAR*shape(y), .20),
                               ramp(self.output[1], -YAW*shape(x), .50))
        return self.output


class Scout(Controller):
    def __init__(self, args):
        super().__init__(args.port)
        self.mode = 'ROS LIVE' if args.drive else ('DEMO' if args.port=='demo' else 'PREVIEW')
        self.drive = args.drive
        self.signs = (-1 if args.reverse_roll else 1, -1 if args.reverse_pitch else 1)
        self.gate = Gate()
        self.fresh = self.beat = -math.inf
        self.xy = STOP
        self.request = self.held = False
        self.failed = False
        self.connected = not self.drive
        self.guard = threading.Lock()
        if args.drive and (not self.cal or PENDING.exists()):
            raise SystemExit('Resolve pending midpoint and calibrate in preview first')
        if args.port!='demo':
            self.bus = Bus(serial.Serial(args.port,1000000,timeout=.05,write_timeout=.05,exclusive=True))
            if any(self.bus.read(i,33)!=0 for i in (1,2)):
                raise SystemExit('Both servos must be in position mode')

    def run(self):
        while True:
            with self.lock:
                start = CLOCK()
                try:
                    self.tick()
                    if not self.cal or self.draft is not None:
                        self.fresh = -math.inf
                    else:
                        for i,row in self.data.items():
                            if row['t'] or not 5 <= row['v'] <= 8.4:
                                raise ValueError('Check torque and voltage')
                        xy = tuple(s*normalize(self.data[i]['p'], self.cal[i])
                                   for i,s in zip((2,1),self.signs))
                        with self.guard:
                            self.xy, self.fresh = xy, start
                        self.note = 'Encoder input verified'
                except Exception as exc:
                    self.live = False
                    self.fresh = -math.inf
                    self.note = str(exc)
                    if self.drive:
                        self.failed = True
                        self.note += " / restart after inspection"
                    self.stop()
                    if self.failed:
                        return
            time.sleep(.025)

    def stop(self):
        with self.guard:
            self.request = False
            self.gate.reset('Stopped')

    def command(self, cmd):
        # Allowlist only. Never dispatch the bench controller's motor commands.
        if cmd=='state':
            self.beat = CLOCK()
        elif cmd=='stop':
            self.stop()
        elif cmd=='enable' and self.drive and not self.failed:
            with self.guard:
                self.request = True
        elif cmd in ('cal','zero','cancel','save') and self.mode=='PREVIEW':
            self.calibrate(cmd)
        elif cmd.startswith('demo/') and self.mode=='DEMO':
            _,x,y = cmd.split('/')
            for i,a in ((1,float(y)),(2,float(x))):
                z,l,h = self.cal[i]
                self.bus.mem[i][56] = z+round(max(-1,min(1,a))*(h if a>0 else -l))

    def update(self, held):
        with self.guard:
            now = CLOCK()
            self.held = held
            valid = self.connected and not self.failed and now-self.fresh < .15 and now-self.beat < .35
            out = self.gate.step(now,*self.xy,held,valid,self.request)
            self.request = False
            return out

    def state(self):
        with self.guard:
            ok = CLOCK()-self.fresh < .15
            x,y = self.xy if ok else STOP
            v,w = self.gate.output if self.drive else (LINEAR*shape(y),-YAW*shape(x))
            return dict(mode=self.mode, note=self.note, rows=self.data, zero=self.center,
                        ranges=self.draft if self.draft is not None else self.cal,
                        calibrating=self.draft is not None, ready=ok, connected=self.connected, x=x,y=y,v=v,w=w,
                        enabled=self.gate.enabled, held=self.held, status=self.gate.note)


def publish(ctl, pin):
    import rclpy
    from geometry_msgs.msg import Twist
    from gpiozero import Button
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('scout_joystick')
    pub = node.create_publisher(Twist,'/cmd_vel',1)
    try:
        with Button(pin, pull_up=True) as switch:
            while rclpy.ok():
                ctl.connected = pub.get_subscription_count() > 0
                msg = Twist()
                msg.linear.x, msg.angular.z = ctl.update(switch.is_pressed)
                pub.publish(msg)
                time.sleep(.025)
    finally:
        ctl.stop()
        for _ in range(5):
            pub.publish(Twist())
            time.sleep(.025)
        node.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('port', nargs='?', default='demo')
    parser.add_argument('--drive',action='store_true')
    parser.add_argument('--switch-bcm',type=int)
    parser.add_argument('--reverse-pitch',action='store_true')
    parser.add_argument('--reverse-roll',action='store_true')
    args = parser.parse_args()
    if args.drive and (args.port=='demo' or args.switch_bcm is None):
        parser.error('Drive requires a physical serial port and --switch-bcm')
    panel.ctl = ctl = Scout(args)
    class Dashboard(panel.Handler):
        def do_GET(self):
            if self.path=='/' and self.headers.get('Host')==panel.host:
                html = Path(__file__).with_name('scout.html').read_bytes()
                return self.respond(html.replace(b'TOKEN_HERE',panel.token.encode()),'text/html; charset=utf-8')
            super().do_GET()

    with panel.ThreadingHTTPServer(('127.0.0.1',8766),Dashboard) as server:
        threading.Thread(target=ctl.run,daemon=True).start()
        print(ctl.mode,'http://'+panel.host,flush=True)
        try:
            if args.drive:
                threading.Thread(target=server.serve_forever,daemon=True).start()
                publish(ctl,args.switch_bcm)
            else:
                server.serve_forever()
        except KeyboardInterrupt:
            pass
