import subprocess, sys, http.client, re, time, json, unittest


class DashboardTests(unittest.TestCase):
    def test_demo(self):
        p = subprocess.Popen([sys.executable,'scout.py'],stdout=subprocess.PIPE)
        try:
            self.assertIn(b'DEMO',p.stdout.readline())
            conn = http.client.HTTPConnection('127.0.0.1',8766,timeout=3)
            conn.request('GET','/')
            html = conn.getresponse().read().decode()
            token = re.search("'X-Key':'([a-f0-9]+)'",html)[1]
            self.assertIn('SCOUT 2.0',html)
            conn.request('POST','/enable')
            self.assertEqual(conn.getresponse().status,403)
            def post(cmd):
                conn.request('POST','/'+cmd,headers={'Origin':'http://127.0.0.1:8766','X-Key':token})
                return json.loads(conn.getresponse().read())
            post('demo/0.5/-1')
            time.sleep(.15)
            s = post('state')
            self.assertEqual(s['v'],-.1)
            self.assertAlmostEqual(s['x'],.5)
            self.assertLess(s['w'],0)
            self.assertFalse(post('enable')['enabled'])
            conn.close()
        finally:
            p.terminate()
            p.wait(timeout=3)
            p.stdout.close()
