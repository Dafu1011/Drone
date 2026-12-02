import copy
import json
import threading
import unittest
from http.client import HTTPConnection
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch, Mock

import numpy as np

from .prediction_server import (PredictionManager, create_server, geometry_fingerprint, running_preview,
                                engine_fingerprint, optical_fingerprint)
from .world import demo_world


class PredictionServerTests(unittest.TestCase):
    def test_only_preview_expires_when_reviewed_optical_evidence_changes(self):
        with TemporaryDirectory() as folder:
            manager = PredictionManager(folder)
            world = demo_world('single', 2)
            world.reviewed_optical_upper = np.full_like(world.surface, np.nan)
            manager.worlds['Scene1'] = world
            geometry = geometry_fingerprint(world)
            result = dict(geometryFingerprint=geometry, engineFingerprint=engine_fingerprint(),
                          opticalFingerprint=optical_fingerprint(world))
            job = dict(id='saved', scene='Scene1', status='complete', result=result)
            manager.folder.mkdir(parents=True)
            (manager.folder/'Scene1-latest.json').write_text(json.dumps(job), encoding='utf8')
            self.assertEqual(manager.latest('Scene1')['status'], 'complete')
            world.reviewed_optical_upper[1, 1] = .2
            self.assertEqual(geometry, geometry_fingerprint(world))
            self.assertEqual(manager.latest('Scene1')['status'], 'stale')
            with self.assertRaisesRegex(ValueError, '光学证据'):
                manager.view({'id': 'saved'})

    def test_fingerprint_includes_coordinate_frame_and_known_mask(self):
        world = demo_world('single', 2)
        original = geometry_fingerprint(world)
        changed = copy.deepcopy(world)
        changed.known[0, 0] = False
        self.assertNotEqual(original, geometry_fingerprint(changed))
        changed = copy.deepcopy(world)
        changed.bounds[0] += 1
        self.assertNotEqual(original, geometry_fingerprint(changed))

    def test_invalid_scene_cannot_be_used_as_saved_file_path(self):
        with TemporaryDirectory() as folder:
            manager = PredictionManager(folder)
            with self.assertRaises(ValueError):
                manager.latest('../outside')
            with self.assertRaises(ValueError):
                manager.build(dict(scene='../outside'))
            self.assertFalse((Path(folder)/'coverage_runs').exists())

    def test_native_maps_require_current_geometry_and_allowlisted_assets(self):
        with TemporaryDirectory() as folder:
            manager = PredictionManager(folder)
            world = demo_world('single', 2)
            manager.worlds['Scene1'] = world
            output = Path(folder)/'coverage_runs'/'scene-maps'/'Scene1'
            output.mkdir(parents=True)
            manifest = dict(scene='Scene1', geometryFingerprint=geometry_fingerprint(world))
            (output/'manifest.json').write_text(json.dumps(manifest), encoding='utf-8')
            (output/'G.png').write_bytes(b'native-overlay')
            (output/'maps.npz').write_bytes(b'numeric-maps')
            self.assertEqual(manager.native_map_asset('Scene1', 'G'), b'native-overlay')
            self.assertEqual(manager.native_map_asset('Scene1'), b'numeric-maps')
            with self.assertRaises(ValueError):
                manager.native_map_asset('../outside', 'G')
            with self.assertRaises(ValueError):
                manager.native_map_asset('Scene1', '../manifest')
            world.surface[0, 0] += 1
            with self.assertRaisesRegex(ValueError, '旧几何'):
                manager.native_map_asset('Scene1', 'G')

    def test_http_defaults_disconnected_and_rejects_foreign_origin(self):
        with TemporaryDirectory() as folder:
            server = create_server(0, PredictionManager(folder))
            thread = threading.Thread(target=server.serve_forever, daemon=True)
            thread.start()
            connection = HTTPConnection('127.0.0.1', server.server_port, timeout=5)
            try:
                self.assertTrue(running_preview(server.server_port))
                with self.assertRaises(OSError):
                    create_server(server.server_port, PredictionManager(folder))
                connection.request('GET', '/api/prediction/health')
                response = connection.getresponse()
                self.assertEqual(response.status, 200)
                self.assertFalse(json.loads(response.read())['flightControl'])
                connection.request('GET', '/api/prediction/live/state')
                response = connection.getresponse()
                self.assertEqual(json.loads(response.read())['status'], 'disconnected')
                connection.request('POST', '/api/prediction/live/start', '{}', {'Content-Type': 'application/json'})
                response = connection.getresponse()
                self.assertEqual(response.status, 400)
                response.read()
                connection.request('POST', '/api/coverage/fly', '{}', {'Content-Type': 'application/json'})
                response = connection.getresponse()
                self.assertEqual(response.status, 404)
                response.read()
                connection.request('POST', '/api/prediction/build', '{}',
                                   {'Origin': 'http://example.com', 'Content-Type': 'application/json'})
                response = connection.getresponse()
                self.assertEqual(response.status, 403)
                response.read()
            finally:
                connection.close()
                server.shutdown()
                server.server_close()
                thread.join(5)

    def test_live_connect_uses_real_scene_validated_preview_and_no_auto_start(self):
        with TemporaryDirectory() as folder:
            manager = PredictionManager(folder)
            world = demo_world('single', 2)
            manager.worlds['Scene2'] = world
            preview = dict(layers=[dict(height=30)], geometryFingerprint=geometry_fingerprint(world),
                           engineFingerprint=engine_fingerprint())
            manager.jobs['test'] = dict(id='test', scene='Scene2', status='complete', result=preview)
            with patch('coverage_mission.exploration_live.ExplorationSession') as factory:
                session = factory.return_value
                session.state.return_value = dict(workerActive=True, connected=True, status='readonly')
                manager.live_connect(dict(id='test', layer=0, camera='0'))
                factory.assert_called_once()
                session.connect.assert_called_once_with(dict(camera='0'))
                session.start.assert_not_called()
                with self.assertRaises(ValueError):
                    manager.live_connect(dict(id='test'))
                manager.live_action('start', dict(budget=120, executionMode='saved-route'))
                session.start.assert_called_once_with(dict(height=30, budget=120))
                session.state.return_value = dict(flightActive=True, status='running')
                with self.assertRaises(ValueError):
                    manager.build(dict(scene='Scene1'))

    def test_offline_preview_during_parked_observation_and_busy_flight(self):
        with TemporaryDirectory() as folder:
            manager = PredictionManager(folder)
            session = manager.live_session = Mock()
            parked = dict(status='readonly', connected=True, vehicleLanded=True, groundWarning={'clearance': 3})
            for command in (None, 'connect', 'disconnect'):
                session.state.return_value = dict(parked, commandPending=command)
                with patch('coverage_mission.prediction_server.threading.Thread') as thread:
                    manager.worker = None
                    self.assertEqual(manager.build({'scene':'single'})['status'], 'running')
                    thread.return_value.start.assert_called_once()
            for fields in (dict(commandPending='start'), dict(flightActive=True),
                           dict(controlAcquisitionPending=True), dict(status='landing_failed')):
                session.state.return_value = dict(parked, **fields)
                with self.assertRaisesRegex(ValueError, '飞行会话'):
                    manager.build({'scene':'single'})
            session.start.assert_not_called()
            session.disconnect.assert_not_called()

    def test_dynamic_setup_requires_explicit_current_scene_and_session(self):
        with TemporaryDirectory() as folder:
            manager = PredictionManager(folder)
            session = manager.live_session = Mock()
            session.scene = 'Scene4'
            session.state.return_value = dict(sessionId='current', status='readonly')
            settings = dict(prepareSceneStart=True, scene='Scene4', sessionId='current', budget=120)
            for changes in ({'scene':'Scene1'}, {'sessionId':'prior'}):
                with self.assertRaisesRegex(ValueError, '场景'):
                    manager.live_action('start', dict(settings, **changes))
            session.start.assert_not_called()
            manager.live_action('start', settings)
            session.start.assert_called_once_with(dict(prepareSceneStart=True, budget=120))

    def test_live_rejects_stale_preview_and_synthetic_scene(self):
        with TemporaryDirectory() as folder:
            manager = PredictionManager(folder)
            world = demo_world('single', 2)
            manager.worlds['Scene2'] = world
            manager.jobs['test'] = dict(id='test', scene='Scene2', status='complete',
                result=dict(layers=[dict(height=30)], geometryFingerprint='old', engineFingerprint=engine_fingerprint()))
            with self.assertRaises(ValueError):
                manager.live_connect(dict(id='test'))
            manager.jobs['test']['scene'] = 'single'
            with self.assertRaises(ValueError):
                manager.live_connect(dict(id='test'))

    def test_observation_reconnect_cannot_disconnect_changed_or_flying_session(self):
        with TemporaryDirectory() as folder:
            manager = PredictionManager(folder)
            with patch('coverage_mission.exploration_live.ExplorationSession') as factory:
                session = factory.return_value
                manager.live_session = session
                session.state.return_value = dict(sessionId='live-2', status='readonly', flightActive=False)
                with self.assertRaises(ValueError):
                    manager.live_action('disconnect', dict(observationOnly=True, sessionId='live-1'))
                session.state.return_value = dict(sessionId='live-2', status='starting', flightActive=False)
                with self.assertRaises(ValueError):
                    manager.live_action('disconnect', dict(observationOnly=True, sessionId='live-2'))
                session.disconnect.assert_not_called()
                session.state.return_value = dict(sessionId='live-2', status='complete', flightActive=False)
                manager.live_action('disconnect', dict(observationOnly=True, sessionId='live-2'))
                session.disconnect.assert_called_once()

    def test_execute_pins_selected_route_and_refuses_wrong_session(self):
        from .saved_route import SavedRouteBuilder
        with TemporaryDirectory() as folder:
            manager = PredictionManager(folder)
            world = demo_world('single', 2)
            preview = dict(id='purple', options=dict(speed=5),
                layers=[dict(height=30,z=30,route=dict(frames=[],duration=0))],
                geometryFingerprint=geometry_fingerprint(world),engineFingerprint=engine_fingerprint())
            manager.jobs['purple']=dict(id='purple',scene='Scene3',status='complete',result=preview)
            session=Mock(world=world,scene='Scene3')
            session.state.return_value=dict(sessionId='current',status='readonly',flightActive=False,commandPending=None)
            manager.live_session=session
            with self.assertRaises(ValueError):
                manager.live_action('execute',dict(id='purple',layer=0,sessionId='old',budget=600))
            session.start.assert_not_called()
            manager.live_action('execute',dict(id='purple',layer=0,sessionId='current',budget=600,
                                               speed=3,height=50,prepareSceneStart=True))
            self.assertIsInstance(session.route_builder,SavedRouteBuilder)
            self.assertEqual(session.route_builder.preview['id'],'purple')
            session.start.assert_called_once_with(dict(budget=600,speed=3,height=30,executionMode='saved-route',
                                                       prepareSceneStart=True))


if __name__ == '__main__':
    unittest.main()
