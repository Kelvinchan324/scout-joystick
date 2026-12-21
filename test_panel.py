"""Run python -m unittest test_panel. Never opens a serial port."""
import unittest
import panel
from threading import Thread
from http.client import HTTPConnection
import json

class Dashboard(unittest.TestCase):
    def setUp(self):
        self.c=panel.Controller('demo')
        self.c.tick()

    def test_travel(self):
        for key,i,end in [('w',1,239),('s',1,-272),('a',2,-673),('d',2,673)]:
            self.setUp()
            c=self.c
            for k,offset in [(key,end),('p' if i==1 else 'r',0)]:
                c.command('arm/10')
                cmd='hold/'+k+'/'+c.ticket
                for _ in range(120):
                    c.command(cmd)
                    c.tick()
                    if not c.active:break
                self.assertEqual(c.data[i]['p'],2048+offset)
                self.assertFalse(c.data[i]['t'])

    def test_dropout_and_replay(self):
        c=self.c
        c.command('arm/5')
        cmd='hold/w/'+c.ticket
        c.command(cmd)
        c.end=0
        c.tick()
        self.assertFalse(c.data[1]['t'])
        c.command('arm/5')
        c.command(cmd)
        self.assertFalse(c.active)

    def test_cap(self):
        c=self.c
        c.command('arm/100')
        self.assertIsNone(c.ticket)
        c.bus.mem[1][48]=75
        c.command('arm/25')
        c.command('hold/w/'+c.ticket)
        self.assertEqual(c.applied,75)
        c.bus.mem[1][48]=900
        with self.assertRaises(panel.Interlock):c.tick()
        c.fault(panel.Interlock('cap changed'))
        self.assertFalse(c.bus.mem[1][40])
        self.assertTrue(c.blocked)

    def test_calibration(self):
        c=self.c
        c.command('cal')
        c.command('zero')
        c.command('arm/10')
        self.assertFalse(c.ticket)
        for d in [-100,130,0]:
            for m in c.bus.mem.values():m[56]=2048+d
            c.tick()
        c.command('save')
        self.assertEqual(c.bounds(1),(-90,117))

    def test_http(self):
        panel.ctl=self.c
        with panel.ThreadingHTTPServer(('127.0.0.1',0),panel.Handler) as server:
            Thread(target=server.serve_forever,daemon=True).start()
            try:
                def request(path,method='GET',key=panel.token):
                    with __import__("contextlib").closing(HTTPConnection(*server.server_address,timeout=2)) as conn:
                        conn.request(method,path,headers={'Host':panel.host,'Origin':'http://'+panel.host,'X-Key':key})
                        r=conn.getresponse()
                        return r.status,r.read()
                self.assertIn(panel.token.encode(),request('/')[1])
                self.assertGreater(len(request('/assembly.bin')[1]),100000)
                self.assertIn(b'renderMesh',request('/view.js')[1])
                self.assertEqual(request('/arm/10','POST','bad')[0],403)
                t=json.loads(request('/arm/10','POST')[1])['ticket']
                self.assertEqual(json.loads(request('/hold/a/'+t,'POST')[1])['active'],2)
                self.assertIsNone(json.loads(request('/stop','POST')[1])['active'])
            finally:server.shutdown()


class CircularControl(unittest.TestCase):
    def setUp(self):
        self.c=panel.Controller('demo')
        self.c.tick()
        self.c.bus.mem[1][48]=100
        self.c.bus.mem[2][16]=750
        self.c.command('arm/max-confirmed')
        self.prefix='xy/'+self.c.ticket+'/'
    def test_point(self):
        c=self.c
        for k in range(150):
            c.command(self.prefix+'point/0.6/-0.8')
            c.tick()
            if k==0:self.assertEqual(c.pair_caps,{1:1000,2:750})
            if not c.active:break
        self.assertEqual([r['p'] for r in c.data.values()],[1806,2497])
        self.assertFalse(c.ticket)
        self.assertEqual(c.data[1]['limit'],100)
        self.assertFalse(any(r['t'] for r in c.data.values()))
    def test_reject(self):
        with self.assertRaises(panel.Interlock):self.c.command(self.prefix+'point/1/1')
        self.assertIsNone(self.c.active)
    def test_pair_failure(self):
        c=self.c
        c.command(self.prefix+'keys/0/1')
        c.bus.mem[2][48]=12
        try:c.tick()
        except panel.Interlock as e:c.fault(e)
        self.assertTrue(c.blocked)
        self.assertFalse(any(r[40] for r in c.bus.mem.values()))
    def test_timeout(self):
        self.c.command(self.prefix+'keys/0.6/-0.8')
        self.c.end=0
        self.c.tick()
        self.assertFalse(self.c.active)
        self.assertFalse(any(r['t'] for r in self.c.data.values()))

class TorqueButtons(unittest.TestCase):
    def setUp(self):
        self.c=panel.Controller('demo')
        self.c.tick()
    def test_hold_disable(self):
        c=self.c
        c.bus.mem[1][56]=2100
        c.command('enable/invalid')
        self.assertFalse(c.active)
        c.command('arm/max-confirmed')
        key=c.ticket
        c.command('enable/'+key)
        self.assertTrue(c.state()['holding'])
        c.command('keep/'+key)
        self.assertEqual(c.commanded,{1:2100,2:2048})
        self.assertTrue(all(row['t']==1 for row in c.data.values()))
        c.command('xy/'+key+'/keys/1/0')
        self.assertFalse(c.state()['holding'])
        c.command('disable')
        c.command('keep/'+key)
        c.command('enable/'+key)
        self.assertFalse(c.active)
        self.assertFalse(any(row['t'] for row in c.data.values()))
    def test_watchdog(self):
        c=self.c
        c.command('arm/10')
        c.command('enable/'+c.ticket)
        c.end=0
        c.tick()
        self.assertFalse(c.active)
        self.assertFalse(any(r['t'] for r in c.data.values()))
    def test_disable_unowned(self):
        self.c.bus.mem[2][40]=1
        self.c.command('disable')
        self.assertEqual(self.c.data[2]['t'],0)

class DirectSession(unittest.TestCase):
    def test_multiple_moves_and_loss(self):
        c=panel.Controller('demo')
        c.tick()
        c.command('power/max')
        key=c.ticket
        self.assertTrue(c.direct and c.active==3)
        for x,y in [(.3,.2),(-.2,.4),(0,0)]:
            for _ in range(100):
                c.command(f'xy/{key}/point/{x}/{y}')
                c.tick()
                if c.hold=='lock':break
            self.assertEqual(c.hold,'lock')
            self.assertEqual(c.ticket,key)
            self.assertTrue(all(r['t'] for r in c.data.values()))
        c.command(f'xy/{key}/keys/1/0')
        c.command('idle/'+key)
        self.assertEqual(c.commanded[2],2054)
        c.command(f'xy/{key}/keys/-1/0')
        c.command('idle/'+key)
        self.assertEqual(c.commanded[2],2048)
        c.end=0
        c.tick()
        self.assertFalse(c.ticket)
        self.assertFalse(any(r['t'] for r in c.data.values()))
    def test_disable(self):
        c=panel.Controller('demo')
        c.tick()
        c.command('power/10')
        self.assertTrue(c.active)
        key=c.ticket
        c.command('disable')
        c.command('idle/'+key)
        self.assertFalse(c.active)
        self.assertFalse(any(r['t'] for r in c.data.values()))

class SpringSetup(unittest.TestCase):
    def setUp(self):
        self.c=panel.Controller('demo')
        self.c.tick()
        self.c.center[1]=42
        self.c.cal[1]=[42,-303,266]
        self.c.bus.mem[1][56]=42

    def test_negative_feedback(self):
        c=self.c
        c.bus.mem[1][56]=0x8007
        c.command('power/10')
        self.assertFalse(c.blocked)
        self.assertIn('-49 ticks',c.note)
        self.assertFalse(c.active)
        c.bus.mem[1][56]=42
        c.command('power/10')
        c.bus.mem[1][56]=0x8007
        c.tick()
        self.assertEqual(c.data[1]['p'],-7)
        self.assertFalse(c.blocked)

    def goal_drift(self,n):
        c=self.c
        def goal(i,pos):
            c.bus.mem[i][40]=1
            c.bus.mem[i][56]=pos+n
        c.bus.goal=goal
        c.command('power/max')

    def test_small_shift_auto_enable(self):
        self.goal_drift(6)
        self.assertEqual(self.c.active,3)
        self.assertTrue(self.c.state()['holding'])

    def test_large_shift_releases_both(self):
        self.goal_drift(17)
        self.assertFalse(self.c.active)
        self.assertIn('17 ticks',self.c.note)
        self.assertFalse(any(r[40] for r in self.c.bus.mem.values()))

    def test_torque_already_on(self):
        self.c.bus.mem[1][40]=1
        self.c.command('power/max')
        self.assertIn('already reports torque ON',self.c.note)
        self.assertFalse(self.c.active)

class SpringTracking(unittest.TestCase):
    def setUp(self):
        self.c=panel.Controller('demo')
        c=self.c
        c.tick()
        c.command('power/max')
        self.ticket=c.ticket
        self.move='xy/'+c.ticket+'/point/0/0.5'
        self.idle='idle/'+c.ticket
        self.goals={}
        c.bus.goal=lambda i,p:self.goals.update({i:p})
    def test_slow_spring_then_hold_and_retarget(self):
        c=self.c
        for _ in range(75):
            c.command(self.move)
            self.assertTrue(c.active)
            pos=c.bus.mem[1][56]
            c.bus.mem[1][56]=min(2172,pos+2)
        self.assertEqual(self.goals[1],2181)
        self.assertIn('Maintaining target',c.note)
        c.bus.mem[1][56]=2181
        for _ in range(5):c.command(self.move)
        self.assertTrue(c.state()['holding'])
        c.bus.mem[1][56]=2165
        for _ in range(15):c.command(self.idle)
        self.assertEqual(c.commanded[1],2181)
        self.assertEqual(c.ticket,self.ticket)
        c.command('xy/'+self.ticket+'/point/0/0')
        self.assertLess(c.commanded[1],2181)
        c.command('disable')
        self.assertFalse(any(r['t'] for r in c.data.values()))
    def test_stall(self):
        c=self.c
        for _ in range(10):c.command(self.move)
        self.assertEqual(c.commanded[1],2072)
        c.progress[1]=(2048,0)
        c.command(self.move)
        self.assertIn('stalled',c.note)
        self.assertFalse(c.active)

class EncoderPID(unittest.TestCase):
    def test_actual_profile(self):
        c=panel.Controller('demo')
        c.tick()
        c.center={1:42,2:109}
        c.cal={1:[42,-303,266],2:[109,-748,748]}
        for i,v in c.center.items():c.bus.mem[i][56]=v
        c.command('power/10')
        for _ in range(25):c.command('xy/'+c.ticket+'/point/-0.09/-0.53')
        self.assertEqual(c.desired,{1:0,2:42})
        self.assertIn('Pitch limited to -14%',c.note)
        self.assertEqual(c.sent[1],0)

    def test_spring_compensation(self):
        from unittest.mock import patch
        c=panel.Controller('demo')
        c.tick()
        with patch('panel.time.monotonic') as clock:
            clock.return_value=100
            c.command('power/10')
            def spring(i,pos):c.bus.mem[i][56]=pos-(7 if i==1 else -5)
            c.bus.goal=spring
            for n in range(140):
                clock.return_value+=.08
                c.command('xy/'+c.ticket+'/point/0.3/0.4' if n<90 else 'idle/'+c.ticket)
                c.tick()
                self.assertTrue(c.active)
                self.assertLessEqual(max(abs(v.trim) for v in c.pid.values()),12)
            print('PID residual ticks', [c.desired[i]-c.data[i]['p'] for i in (1,2)])
            self.assertTrue(all(abs(c.desired[i]-c.data[i]['p'])<=2 for i in (1,2)))
            self.assertEqual(c.hold,'lock')
            c.command('xy/'+c.ticket+'/point/0/0')
            self.assertEqual(c.pid[1].trim,0)
            c.command('disable')
            self.assertFalse(c.active)
    def test_antiwindup(self):
        pid=panel.PositionPID()
        for n in range(100):
            self.assertEqual(pid.update(0,7,n*.1,0,200),0)
        self.assertEqual(pid.integral,0)

class SpeedAndHome(unittest.TestCase):
    def test_speed_and_south(self):
        from unittest.mock import patch
        cycles=[]
        with patch('panel.time.monotonic') as clock:
            for speed in (5,25,50,100):
                clock.return_value=100
                c=panel.Controller('demo')
                c.tick()
                c.command('power/10')
                for x,y,goal in [(0,-1,(1776,2048)),(.6,.5,(2181,2497)),(0,0,(2048,2048))]:
                    for n in range(600):
                        clock.return_value+=.07
                        c.command(f'xy/{c.ticket}/point/{x}/{y}/{speed}')
                        c.tick()
                        self.assertTrue(c.active)
                        if c.hold=='lock':break
                    self.assertEqual(tuple(r['p'] for r in c.data.values()),goal)
                    if y==-1:cycles.append(n)
                c.command('disable')
        print('South move cycles for 5,25,50,100%',cycles)
        self.assertTrue(all(a>b for a,b in zip(cycles,cycles[1:])))
    def test_invalid_speed(self):
        c=panel.Controller('demo')
        c.tick()
        c.command('power/10')
        with self.assertRaises(panel.Interlock):c.command(f'xy/{c.ticket}/keys/0/1/0')

class LiveTracking(unittest.TestCase):
    def test_south_midpoint(self):
        from unittest.mock import patch
        with patch('panel.time.monotonic') as clock:
            clock.return_value=1.
            c=panel.Controller('demo')
            c.tick()
            for i,z in [(1,42),(2,109)]:
                c.center[i]=c.cal[i][0]=c.bus.mem[i][56]=z
            for expected in [-42,-209]:
                c.command('power/10')
                for n in range(150):
                    clock.return_value+=.02
                    c.command('xy/'+c.ticket+'/point/0.4/-0.69/100')
                    if c.hold=='lock':break
                c.tick()
                self.assertEqual(c.data[1]['p']-c.center[1],expected)
                self.assertEqual(c.data[2]['p']-c.center[2],299)
                c.command('disable')
                for i in (1,2):c.bus.mem[i][56]=c.center[i]
                c.command('midpoint/CENTER-BOTH')
    def test_stream_timeout(self):
        from unittest.mock import patch
        with patch('panel.time.monotonic') as clock:
            clock.return_value=1.
            c=panel.Controller('demo')
            c.tick()
            c.command('power/10')
            for n in range(10):
                clock.return_value+=.02
                c.command(f'xy/{c.ticket}/point/{.5+n*.02}/0/100')
            self.assertGreater(c.velocity,150)
            deadline=c.end
            for n in range(18):
                clock.return_value+=.02
                c.vector(c.stream,internal=True)
                self.assertEqual(c.end,deadline)
            self.assertIsNone(c.stream)
            self.assertFalse(c.active)
