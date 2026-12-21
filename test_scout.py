import argparse
import json
import http.client
import threading
import time
import unittest
import panel
import scout


class Tests(unittest.TestCase):
    def test_wrap_and_asymmetry(self):
        a = [3987,-297,273]
        self.assertEqual(scout.normalize(164,a),1.)
        self.assertEqual(scout.normalize(3690,a),-1.)
        self.assertEqual(scout.normalize(-109,a),0.)
        with self.assertRaises(ValueError):
            scout.normalize(999,a)
        with self.assertRaises(ValueError):
            scout.normalize(0,[0,-3,150])

    def armed(self):
        g = scout.Gate()
        g.step(1,0,0,False,True)
        g.step(1.03,0,0,False,True,True)
        g.step(1.06,0,0,True,True)
        self.assertTrue(g.running)
        return g

    def test_release_fault_timeout(self):
        for t,held,valid in [(1.12,False,True),(1.12,True,False),(1.5,True,True)]:
            g = self.armed()
            v,w = g.step(1.09,1,1,True,True)
            self.assertTrue(0<v<.01 and -.02<w<0)
            self.assertEqual(g.step(t,1,1,held,valid),scout.STOP)
            self.assertFalse(g.enabled)
            self.assertEqual(g.step(t+.03,1,1,True,True),scout.STOP)

    def test_neutral_start(self):
        for y,held in [(0,True),(.2,False)]:
            g = scout.Gate()
            g.step(1,0,0,False,True)
            g.step(1.03,0,y,held,True,True)
            self.assertFalse(g.enabled)

    def test_limits_and_deadband(self):
        g = self.armed()
        for i in range(40):
            out = g.step(1.09+i*.03,-1,-1,True,True)
        self.assertEqual(out,(-.1,.25))
        self.assertEqual(g.step(2.29,.05,.05,True,True),scout.STOP)

    def demo(self):
        ctl = scout.Scout(argparse.Namespace(port='demo',drive=False,
            reverse_roll=False,reverse_pitch=False))
        ctl.tick()
        return ctl

    def test_read_only(self):
        ctl = self.demo()
        for k in ['power/max','midpoint/CENTER-BOTH','enable','arm/10','disable']:
            ctl.command(k)
        self.assertFalse(ctl.active or ctl.request)
        self.assertFalse(any(r['t'] for r in ctl.data.values()))

    def test_browser_and_serial_timeout(self):
        for attr in ['fresh','beat']:
            ctl = self.demo()
            ctl.gate = self.armed()
            now = scout.CLOCK()
            ctl.gate.last = now-.03
            ctl.fresh = ctl.beat = now
            ctl.xy = (1,1)
            self.assertNotEqual(ctl.update(True),scout.STOP)
            setattr(ctl,attr,now-1)
            self.assertEqual(ctl.update(True),scout.STOP)
            self.assertFalse(ctl.gate.enabled)
