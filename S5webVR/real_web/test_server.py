import http.client
import json
import tempfile
import threading
import time
import unittest
from pathlib import Path
from .server import Camera, Hub, Recorder, Server


class HttpTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.rec = Recorder(self.temp.name)
        self.hub = Hub(self.rec)
        self.server = Server(('127.0.0.1', 0), self.hub, Camera(None), 'a'*20, self.temp.name)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.host = '127.0.0.1:%d' % self.server.server_port

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join()
        self.rec.close()
        self.temp.cleanup()

    def request(self, method, path, body=None, headers=None):
        conn = http.client.HTTPConnection('127.0.0.1', self.server.server_port, timeout=2)
        conn.request(method, path, body, headers or {})
        response = conn.getresponse()
        result = response.status, response.read()
        conn.close()
        return result

    def test_input_origin_feedback_token_and_recording(self):
        hand = {'pose':[0,0,0,0,0,0,1], 'grip':0, 'trigger':0}
        payload = json.dumps({'id':1, 'seq':1, 'focused':True, 'left':hand, 'right':hand})
        headers = {'Content-Type':'application/json'}
        self.assertEqual(self.request('POST','/api/input',payload,headers)[0],403)
        headers['Origin']='http://'+self.host
        self.assertEqual(self.request('POST','/api/input',payload,headers)[0],200)
        code, data = self.request('GET','/api/input')
        self.assertEqual(code,200)
        self.assertTrue(json.loads(data)['armed'])
        self.assertEqual(self.request('POST','/api/feedback','{}',{'Content-Type':'application/json'})[0],403)
        self.assertEqual(self.request('POST','/api/feedback','{"state":"actual"}',{'Content-Type':'application/json','X-Bridge-Token':'a'*20})[0],200)
        status=json.loads(self.request('GET','/api/status')[1])
        self.assertTrue(status['feedback']['fresh'])
        self.assertEqual(status['feedback']['data']['state'],'actual')
        self.assertFalse(status['camera']['fresh'])
        self.rec.queue.join()
        code, listings = self.request('GET','/api/recordings')
        name=json.loads(listings)[0]
        code, log = self.request('GET','/replay/'+name+'/events.jsonl')
        self.assertEqual(code,200)
        self.assertEqual([json.loads(row)['kind'] for row in log.splitlines()],['input','feedback'])
        self.assertEqual(self.request('GET','/replay/'+name+'/../server.py')[0],404)

    def test_stale_input_and_feedback(self):
        hand = {'pose':[0,0,0,0,0,0,1], 'grip':0, 'trigger':0}
        self.hub.receive({'id':1, 'seq':1, 'focused':True, 'left':hand, 'right':hand}, now=10)
        self.assertFalse(self.hub.snapshot(now=10.25)['armed'])
        self.hub.update_feedback({'q': [1,2,3]}, now=10)
        self.assertFalse(self.hub.feedback_snapshot(now=10.5)['fresh'])

if __name__ == '__main__': unittest.main()
