"""The key watcher must leave the keyboard alone while the takeoff prompt is open."""
import os
import threading
import time
import unittest

from gcs.keyboard import KeyWatcher


class TestPause(unittest.TestCase):
    def run_watcher(self, paused):
        r, w = os.pipe()
        k = KeyWatcher()
        k.enabled = False
        if paused:
            k._paused.set()
        t = threading.Thread(target=k._run, args=(r,), daemon=True)
        t.start()
        os.write(w, b'yes\n')
        time.sleep(0.2)
        k._stop.set()
        t.join(1.0)
        os.close(w)
        left = os.read(r, 16) if paused else b''
        os.close(r)
        return left

    def test_paused_watcher_reads_nothing(self):
        self.assertEqual(self.run_watcher(True), b'yes\n')

    def test_space_lands_when_running(self):
        r, w = os.pipe()
        k = KeyWatcher()
        k.enabled = False
        t = threading.Thread(target=k._run, args=(r,), daemon=True)
        t.start()
        os.write(w, b' ')
        self.assertTrue(k.land.wait(1.0))
        k._stop.set()
        t.join(1.0)
        os.close(r)
        os.close(w)


if __name__ == '__main__':
    unittest.main()
