"""v1调试视觉的图像、串口生命周期与硬件循环替身测试，不需要连接相机。"""
import importlib.util
import itertools
import math
from pathlib import Path
import sys
import tempfile
import types
import unittest
from unittest.mock import patch

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


v = load('debug_vision', ROOT/'yundong_part/vision_debug/main.py')
reference = load('competition_vision', ROOT/'camera/MaixVision/main.py')
ring_examples = load('ring_examples', ROOT/'yundong_partv2/tests/ring_vision_test.py')
BGR = {1: (25, 25, 220), 2: (25, 220, 220), 3: (145, 30, 30),
       4: (25, 200, 25), 5: (20, 20, 20), 6: (230, 195, 50)}


def thresholds():
    centers = {name: np.array(value, np.float32) for name, value in v.DEFAULT_HSV_CENTER.items()}
    for i, color in BGR.items():
        centers[v.COLORS[i]] = cv2.cvtColor(np.array([[color]], np.uint8), cv2.COLOR_BGR2HSV)[0, 0]
    return centers, {name: np.array((8, 8, 8), np.float32) for name in centers}, set(centers)


def make_engine():
    with patch.object(v, 'load_hsv_thresholds', return_value=thresholds()):
        return v.Engine(v.defaults())


def objects(colors=(1, 2, 3), points=((100., 145.), (250., 160.), (400., 175.)), missing=()):
    return [dict(color=c, center=p, area=100.) for i, (c, p) in enumerate(zip(colors, points)) if i not in missing]


def material_frame(items):
    frame = np.full((320, 512, 3), 235, np.uint8)
    for color, point in items:
        cv2.ellipse(frame, point, (20, 16), 0, 0, 360, BGR[color], -1)
    return frame


class ProtocolTests(unittest.TestCase):
    def test_v1_requests_and_old_business_rejection(self):
        for frame, expected in [
            ('CAM,1,QR', (1, 'QR', 0)), ('CAM,2,IDLE', (2, 'IDLE', 0)),
            ('CAM,3,TABLE,123,256.0,160.0', (3, 'TABLE', 123, 256., 160.)),
            ('CAM,4,RING,2', (4, 'RING', 2)), ('CAM,5,OCCUPIED,651,256.0,160.0', (5, 'OCCUPIED', 651, 256., 160.)),
            ('CAM,6,PARALLEL,2', (6, 'PARALLEL', 2)), ('CAM,7,PARALLEL,651', (7, 'PARALLEL', 651)),
            ('ACK,7', (7, 'ACK', 0)),
        ]:
            self.assertEqual(v.parse_request(frame), expected)
        for frame in ('CAM,0,QR', 'CAM,1,PICK,1', 'CAM,1,NEAR,1', 'CAM,1,PARALLEL,1',
                      'CAM,1,OCCUPIED,111', 'CAM,1,TABLE,123,512.0,160.0', 'DBG,1,QR'):
            self.assertIsNone(v.parse_request(frame), frame)

    def test_split_crlf_binary_and_oversized_commands(self):
        receiver = v.LineReceiver()
        self.assertEqual(receiver.feed(b'CAM,42,RI'), [])
        self.assertEqual(receiver.feed(b'NG,2\r\nACK,42\n'), [(42, 'RING', 2), (42, 'ACK', 0)])
        self.assertEqual(receiver.feed(b'\xff\n'+b'x'*80+b'\nCAM,43,QR\n'), [(43, 'QR', 0)])
        self.assertEqual((receiver.accepted, receiver.rejected), (3, 2))

    def test_ack_stops_both_valid_and_confirmed_none_results(self):
        frame = material_frame(((1, (256, 160)),))
        for visible in (False, True):
            engine = make_engine()
            engine.select((42, 'TABLE', 123))
            engine.select((42, 'ACK', 0))
            self.assertTrue(engine.active())  # 尚未发过回复，不受提前ACK影响。
            for _ in range(3):
                result = engine.process(frame if visible else np.full_like(frame, 235))
            self.assertIn(',TABLE,' if visible else ',NONE', result)
            engine.select((41, 'ACK', 0))
            self.assertTrue(engine.active())
            engine.select((42, 'ACK', 0))
            self.assertFalse(engine.active())
            engine.detector = types.SimpleNamespace(materials=lambda *args: self.fail('ACK后不应识别'))
            self.assertIsNone(engine.process(frame))
            engine.select((42, 'TABLE', 123))
            self.assertFalse(engine.active())  # 旧编号补发不重新启动。
            engine.select((43, 'TABLE', 123))
            self.assertTrue(engine.active())

    def test_idle_and_new_request_do_not_keep_old_stability(self):
        engine = make_engine()
        frame = ring_examples.rings()
        for _ in range(2):
            self.assertIsNone(engine.process(frame))
        engine.select((42, 'RING', 2))
        for _ in range(2):
            self.assertEqual(engine.process(frame), 'VISION,42,NONE\n')
        engine.select((43, 'RING', 2))
        self.assertEqual(engine.process(frame), 'VISION,43,NONE\n')
        self.assertEqual(len(engine.stable.samples), 1)
        engine.select((44, 'IDLE', 0))
        self.assertIsNone(engine.process(frame))
        self.assertIsNone(engine.ring_points)
        self.assertIsNone(engine.center)


class ImageTests(unittest.TestCase):
    def test_all_six_raw_colors_match_v2_coordinates(self):
        for color in BGR:
            engine = make_engine()
            frame = material_frame(((color, (250, 150)),))
            original = frame.copy()
            obj = reference.single_material(reference.Detector(reference.defaults(), engine.table), frame, (256, 160))
            engine.select((42, 'TABLE', 123))
            for _ in range(3):
                result = engine.process(frame)
            self.assertEqual(engine.objects[0]['color'], color)
            np.testing.assert_allclose(engine.center, np.rint(obj['center']))
            self.assertTrue(result.startswith('VISION,42,TABLE,123,'))
            np.testing.assert_array_equal(frame, original)

    def test_raw_any_single_block_nearest_requested_center(self):
        engine = make_engine()
        engine.select((42, 'TABLE', 123, 380., 160.))
        for _ in range(3):
            engine.process(material_frame(((1, (100, 160)), (2, (380, 160)))))
        self.assertEqual(engine.objects[0]['color'], 2)
        np.testing.assert_allclose(engine.center, (380., 160.), atol=2.)

    def test_unmarked_hsv_does_not_claim_a_material(self):
        engine = make_engine()
        engine.table.calibrated.clear()
        engine.select((42, 'TABLE', 123))
        self.assertEqual(engine.process(material_frame(((1, (250, 150)),))), 'VISION,42,NONE\n')
        self.assertIn('NEED HSV', engine.state)

    def test_real_circle_v2_sample_and_oblique_uneven_rings(self):
        sample = cv2.imread(str(ROOT/'camera/MaixVision/circle_v2_subpixel_preview.jpg'))
        self.assertIsNotNone(sample)
        for frame in (cv2.resize(sample, (512, 320)), ring_examples.rings(ratio=.5),
                      ring_examples.rings(gradient=True), ring_examples.rings(((75, 150), (175, 180), (425, 150)))):
            engine = make_engine()
            engine.select((42, 'RING', 2))
            expected = reference.Detector(reference.defaults()).rings(frame)
            for _ in range(3):
                result = engine.process(frame)
            np.testing.assert_allclose(engine.ring_points, expected, atol=.01)
            np.testing.assert_allclose(engine.center, expected[1], atol=.01)
            self.assertTrue(result.startswith('VISION,42,RING,2,'))

    def test_partial_rings_display_candidates_without_reporting_three(self):
        engine = make_engine()
        frame = ring_examples.rings(((120, 180), (256, 180)))
        engine.select((42, 'RING', 2))
        self.assertEqual(engine.process(frame), 'VISION,42,NONE\n')
        np.testing.assert_allclose(engine.ring_points, ((120, 180), (256, 180)), atol=2.)
        self.assertIn('2 TARGETS', engine.state)
        self.assertIsNone(engine.center)

    def test_parallel_three_coordinates_immediate_without_another_three_frames(self):
        frame = ring_examples.rings(((100, 140), (250, 155), (400, 170)))
        engine = make_engine()
        engine.select((42, 'PARALLEL', 2))
        self.assertTrue(engine.process(frame).startswith('VISION,42,PARALLEL,2,'))
        angle, spread = v.parallel_info(engine.ring_points)
        self.assertAlmostEqual(angle, math.degrees(math.atan(.1)), delta=.2)
        self.assertAlmostEqual(spread, 30., delta=1.)

    def test_each_missing_occupied_slot_and_all_color_orders(self):
        for colors in itertools.permutations((1, 5, 6)):
            for missing in range(3):
                engine = make_engine()
                items = objects(colors, missing=(missing,))
                engine.detector = types.SimpleNamespace(materials=lambda *args: items)
                target = int(''.join(map(str, colors)))
                engine.select((42, 'OCCUPIED', target))
                for _ in range(3):
                    result = engine.process(None)
                self.assertEqual(result, f'VISION,42,OCCUPIED,{target},250.0,160.0\n')
                self.assertEqual(engine.inferred_slot, missing)
                self.assertEqual(len(engine.objects), 2)
                engine.select((43, 'PARALLEL', target))
                self.assertEqual(engine.process(None),
                    f'VISION,43,PARALLEL,{target},100.0,145.0,250.0,160.0,400.0,175.0\n')

    def test_occupied_one_or_duplicate_colors_not_inferred(self):
        for items in (objects(missing=(1, 2)), objects(missing=(1,))+objects(missing=(1,))):
            engine = make_engine()
            engine.detector = types.SimpleNamespace(materials=lambda *args: items)
            engine.select((42, 'OCCUPIED', 123))
            for _ in range(4):
                self.assertEqual(engine.process(None), 'VISION,42,NONE\n')

    def test_status_contains_raw_coordinates_errors_and_inferred_marker(self):
        engine = make_engine()
        engine.detector = types.SimpleNamespace(materials=lambda *args: objects(missing=(1,)))
        engine.select((42, 'OCCUPIED', 123))
        for _ in range(3):
            engine.process(None)
        frame = np.zeros((320, 512, 3), np.uint8)
        labels = []
        with patch.object(v.cv2, 'putText', side_effect=lambda image, text, *args: labels.append(text)):
            show = v.draw_status(frame, engine, v.LineReceiver(), 50, 'VISION,42,OCCUPIED,123,250,160\n', 30., 10.)
        self.assertEqual(show.shape, (480, 512, 3))
        self.assertTrue(any('P:(250.0,160.0) dX:-6.0 dY:+0.0' in s for s in labels))
        self.assertTrue(any('EST-M(250.0,160.0)' in s for s in labels))
        self.assertTrue(any('ANGLE:' in s and 'deg' in s for s in labels))
        np.testing.assert_array_equal(frame, np.zeros_like(frame))
        engine.select((42, 'ACK', 0))
        labels.clear()
        with patch.object(v.cv2, 'putText', side_effect=lambda image, text, *args: labels.append(text)):
            v.draw_status(frame, engine, v.LineReceiver(), 50, '', 0., 10.)
        self.assertTrue(any('DEBUG OFF' in s for s in labels))
        self.assertFalse(any('EST-M' in s for s in labels))  # 停止后不把旧坐标画在实时视频上。


class RuntimeTests(unittest.TestCase):
    def run_loop(self, commands, capture_error=None):
        reads = iter(commands)
        displayed, sent, engines, closed = [], [], [], []
        frames = ring_examples.rings()
        calls = 0
        current_time = 100.
        steps = 0
        def need_exit():
            nonlocal steps
            steps += 1
            return steps > len(commands)
        def now():
            nonlocal current_time
            current_time += .12
            return current_time
        real_engine = v.Engine
        def engine_factory(cfg):
            with patch.object(v, 'load_hsv_thresholds', return_value=thresholds()):
                engine = real_engine(cfg)
            engines.append(engine)
            return engine
        def rings(detector, frame):
            nonlocal calls
            calls += 1
            np.testing.assert_array_equal(frame, frames)  # 绘制坐标前先识别原始图像。
            detector.ring_centers = [np.array(p) for p in ((120., 180.), (256., 180.), (392., 180.))]
            return np.array(detector.ring_centers)
        serial = types.SimpleNamespace(read=lambda: next(reads), write=lambda data: sent.append(data), close=lambda: closed.append('UART'))
        cam = types.SimpleNamespace(read=lambda: frames.copy(), close=lambda: closed.append('camera'))
        maix = types.ModuleType('maix')
        maix.camera = types.SimpleNamespace(Camera=lambda *args: cam)
        maix.display = types.SimpleNamespace(Display=lambda: types.SimpleNamespace(show=lambda frame: displayed.append(frame)))
        maix.image = types.SimpleNamespace(cv2image=lambda frame, **kwargs: frame.copy(), image2cv=lambda frame, **kwargs: frame.copy())
        maix.app = types.SimpleNamespace(need_exit=need_exit)
        maix.touchscreen = types.SimpleNamespace(TouchScreen=lambda: types.SimpleNamespace(read=lambda: (0, 0, False)))
        lamp = types.SimpleNamespace(update=lambda request: None, close=lambda: closed.append('light'))
        def select_qr(request):
            if request and request[1] == 'QR':
                self.assertTrue(displayed)  # 开USB前已在屏幕显示有效指令。
        qr = types.SimpleNamespace(select=select_qr, read=lambda: None,
            state='USB QR CAMERA OPEN FAILED', close=lambda: closed.append('USB'))
        with patch.dict(sys.modules, {'maix': maix}), patch.object(v, 'load_config', return_value=(v.defaults(), 'TEST')), \
             patch.object(v, 'open_camera_uart', return_value=serial), patch.object(v, 'TaskLight', return_value=lamp), \
             patch.object(v, 'Engine', side_effect=engine_factory), patch.object(v.Detector, 'rings', rings), \
             patch.object(v.time, 'monotonic', side_effect=now), patch.object(v.time, 'sleep'), \
             patch.object(v, 'UsbQrCamera', return_value=qr), patch.object(v, 'save_error_log') as error_log:
            if capture_error:
                with patch.object(v, 'read_material_frame', side_effect=capture_error):
                    if isinstance(capture_error, MemoryError):
                        with self.assertRaises(MemoryError):
                            v.main()
                    else:
                        v.main()
            else:
                v.main()
            if isinstance(capture_error, MemoryError):
                error_log.assert_called_once()
            else:
                error_log.assert_not_called()
        self.assertEqual(set(closed), {'UART', 'camera', 'light', 'USB'})
        return sent, calls, engines[0], displayed

    def test_real_main_loop_requests_retries_ack_then_idle_preview(self):
        sent, calls, engine, displayed = self.run_loop([
            b'', b'CAM,42,RING,2\n', b'CAM,42,RING,2\n', b'', b'ACK,42\n', b'CAM,42,RING,2\n', b'CAM,43,IDLE\n'])
        self.assertEqual(calls, 3)
        self.assertEqual(sent, [b'VISION,42,NONE\n', b'VISION,42,NONE\n', b'VISION,42,RING,2,256.0,180.0\n'])
        self.assertFalse(engine.active())
        self.assertGreaterEqual(len(displayed), 7)

    def test_failed_material_capture_does_not_report_none(self):
        sent, calls, _, _ = self.run_loop([b'CAM,42,RING,2\n', b'', b''], capture_error=ValueError('frame missing'))
        self.assertEqual(sent, [])
        self.assertEqual(calls, 0)

    def test_missing_usb_camera_does_not_substitute_material_or_report_code(self):
        sent, calls, engine, _ = self.run_loop([b'CAM,42,QR\n', b'', b''])
        self.assertEqual(sent, [])
        self.assertEqual(calls, 0)
        self.assertIn('USB QR CAMERA OPEN FAILED', engine.state)

    def test_fatal_memory_error_closes_resources_and_prints_stage(self):
        self.run_loop([b'CAM,42,RING,2\n'], capture_error=MemoryError('simulated OOM'))

    def test_error_report_is_saved_with_command_and_traceback(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'vision_debug_error.log'
            try:
                raise ValueError('bad sample')
            except ValueError:
                v.save_error_log('Process RING', (42, 'RING', 2), str(path))
            report = path.read_text(encoding='utf-8')
            self.assertIn('20261112-v1-debug', report)
            self.assertIn('Process RING', report)
            self.assertIn('(42,', report)
            self.assertIn('ValueError: bad sample', report)


if __name__ == '__main__':
    unittest.main(verbosity=2)
