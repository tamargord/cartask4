"""Exercise the same keyed HTTP endpoints as the mobile dashboard."""
import io
import json
from http.server import ThreadingHTTPServer
from threading import Thread
from urllib.request import Request, urlopen
from urllib.error import HTTPError
import unittest
import zipfile
from src.web.__main__ import Race, Handler


class RaceApiTests(unittest.TestCase):
    def test_settings_start_history_and_download(self):
        with ThreadingHTTPServer(('127.0.0.1',0),Handler) as server:
            server.key = 'test-session'
            server.race = Race(False)
            thread = Thread(target=server.serve_forever,daemon=True)
            thread.start()
            try:
                def post(route,**headers):
                    url = f'http://127.0.0.1:{server.server_port}/{route}'
                    headers = {'X-Key':server.key,'X-Owner':'test','X-Limit':'1',**headers}
                    with urlopen(Request(url,method='POST',headers=headers),timeout=5) as res:
                        return res.read()
                with self.assertRaises(HTTPError) as denied:
                    post('history',**{'X-Key':'bad'})
                self.assertEqual(denied.exception.code,403)
                denied.exception.close()
                with self.assertRaises(HTTPError) as invalid:
                    post('start',**{'X-Options':'{"near":-1}'})
                self.assertEqual(invalid.exception.code,409)
                invalid.exception.close()
                opts = {'algorithm':'pd','layout':'compact','top':62}
                response = json.loads(post('start',**{'X-Options':json.dumps(opts)}))
                self.assertTrue(response['active'])
                for _ in range(40):
                    server.race.worker.join(.1)
                    state = json.loads(post('state'))
                    if not state['active']:
                        break
                self.assertEqual(state['reason'],'Time limit reached')
                rid = state['recording']
                self.assertIn(rid,[row['id'] for row in json.loads(post('history'))])
                payload = post('download',**{'X-Race':rid})
                with zipfile.ZipFile(io.BytesIO(payload)) as archive:
                    self.assertIsNone(archive.testzip())
                    cfg = json.loads(archive.read('config.json'))
                    self.assertEqual(cfg['controller']['algorithm'],'pd')
                    self.assertEqual(cfg['controller']['top'],62)
                    self.assertEqual(cfg['layout'],'compact')
                    self.assertIn('overlay.mp4',archive.namelist())
            finally:
                server.shutdown()
                thread.join()

    def test_continuous_start_and_emergency_stop(self):
        from unittest.mock import Mock
        with ThreadingHTTPServer(('127.0.0.1',0),Handler) as server:
            server.key = 'test-session'
            race = server.race = Race(False)
            thread = Thread(target=server.serve_forever,daemon=True)
            thread.start()
            def post(action, limit):
                headers = {'X-Key':server.key,'X-Owner':'driver','X-Limit':limit}
                url = f'http://127.0.0.1:{server.server_port}/{action}'
                with urlopen(Request(url,method='POST',headers=headers),timeout=5) as res:
                    return json.load(res)
            try:
                with self.assertRaises(HTTPError) as invalid:
                    post('start','continuous')
                self.assertEqual(invalid.exception.code,409)
                invalid.exception.close()
                race.physical = True
                race.hardware = Mock(side_effect=lambda limit: 'Stopped' if race.stop.wait(2) else 'Timeout')
                with self.assertRaises(HTTPError) as invalid:
                    post('start','0')
                invalid.exception.close()
                state = post('start','continuous')
                self.assertIsNone(state['limit'])
                self.assertTrue(state['active'])
                post('stop','continuous')
                race.worker.join(3)
                race.hardware.assert_called_once_with(None)
                self.assertEqual(race.reason,'Stopped by operator')
                self.assertIsNone(race.run)
            finally:
                server.shutdown()
                thread.join()
