import unittest
from unittest.mock import Mock, patch

import numpy as np
from src.LRCP_VINS import live
from src.LRCP_VINS import camera


class CameraReaderTests(unittest.TestCase):
    def setUp(self):
        self.frame = np.zeros((720, 1280, 3), np.uint8)
        self.cap = Mock()
        self.cap.read.return_value = True, self.frame
        self.log = []
        clock = patch.object(live.time, 'monotonic_ns', return_value=1_000_000_000)
        self.now = clock.start()
        self.addCleanup(clock.stop)
        self.reader = live.CameraReader(self.cap, self.log.append)
        self.cap.get.return_value = 1000.
        self.assertEqual(self.reader.read()[0], 1_000_000_000)

    def test_timestamps(self):
        for raw, reason in [(1000., 'duplicate'), (999., 'reversed'),
                            (0., 'missing'), (np.nan, 'missing'),
                            (1300., 'skew')]:
            self.cap.get.return_value = raw
            self.assertIsNone(self.reader.read())
            self.assertIn(reason, self.log[-1])
        self.assertEqual(self.reader.prev, 1_000_000_000)
        self.now.return_value = 1_300_000_000
        self.cap.get.return_value = 1050.
        self.assertIsNone(self.reader.read())
        self.assertIn('skew', self.log[-1])
        self.cap.get.return_value = 1299.
        self.assertEqual(self.reader.read()[0], 1_299_000_000)
        self.assertIn('recovered', self.log[-1])
        self.assertEqual(self.reader.dropped, 6)
        self.assertEqual(self.reader.consecutive, 0)

    def test_failed_read_and_bad_shape(self):
        self.cap.read.side_effect = [(False, None), live.cv.error('decode'),
                                     (True, self.frame[:50]), (True, self.frame)]
        self.cap.get.return_value = 1033.
        for _ in range(3):
            self.assertIsNone(self.reader.read())
        self.assertEqual(self.reader.read()[0], 1_033_000_000)

    def test_timeout(self):
        self.cap.read.return_value = False, None
        self.now.return_value += 501_000_000
        with self.assertRaisesRegex(RuntimeError, 'read failed'):
            self.reader.read()

    def test_gap(self):
        self.now.return_value += 400_000_000
        self.cap.get.return_value = 1550.
        with self.assertRaisesRegex(RuntimeError, 'frame timestamp gap'):
            self.reader.read()

    def test_native_yuyv(self):
        raw = np.full((360,640,2), 180, np.uint8)
        raw[:,:,0] = np.arange(640, dtype=np.uint8)
        self.cap.read.return_value = True, raw
        stamp,gray = live.CameraReader(self.cap, self.log.append, 'yuyv').read()
        self.assertEqual(stamp, 1_000_000_000)
        self.assertTrue(gray.flags.c_contiguous)
        np.testing.assert_array_equal(gray, raw[:,:,0])
        np.testing.assert_array_equal(camera.grayscale(raw.reshape(1,-1),'yuyv'), gray)

    def test_native_mjpg(self):
        ok,buf = live.cv.imencode('.jpg', np.full((360,640), 96, np.uint8))
        self.assertTrue(ok)
        gray = camera.grayscale(buf.reshape(1,-1),'mjpg')
        self.assertEqual(gray.shape,(360,640))
        self.assertEqual(int(gray.mean()),96)
        with self.assertRaises(ValueError):
            camera.grayscale(buf.reshape(1,-1),'yuyv')
        with self.assertRaises(ValueError):
            camera.grayscale(np.zeros((1,32),np.uint8),'mjpg')

    def test_reject_negotiated_fallback(self):
        with patch.object(camera.cv, 'VideoCapture') as factory:
            cap = factory.return_value
            cap.get.side_effect = [live.cv.VideoWriter_fourcc(*'MJPG'),1280,720,30]
            with self.assertRaises(RuntimeError):
                camera.open_camera('fake','yuyv')
            cap.release.assert_called_once()
