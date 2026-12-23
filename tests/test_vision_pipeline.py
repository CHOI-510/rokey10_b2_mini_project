"""Deterministic offline regression of the shared latest-frame handoff."""
import threading
import unittest

from mini_vision.latest_frame import LatestFrameBuffer, valid_stamp


class VisionPipelineTests(unittest.TestCase):
    def test_latest_only_preserves_timestamp_and_payload(self):
        clock = lambda: 20.
        buffer = LatestFrameBuffer(clock)
        self.assertEqual(buffer.offer("first", 100.), (True, None))
        accepted, dropped = buffer.offer("second", 101.)
        self.assertTrue(accepted)
        self.assertEqual((dropped.payload, dropped.stamp), ("first", 100.))
        job = buffer.take()
        self.assertEqual((job.payload, job.stamp, job.queued_at, job.sequence), ("second", 101., 20., 2))
        self.assertIsNone(buffer.take())
        self.assertEqual(buffer.counts(), {"offered":2,"taken":1,"overwritten":1,"pending":0})

    def test_burst_does_not_accumulate_fifo(self):
        buffer = LatestFrameBuffer()
        for i in range(500):
            buffer.offer(i, i+1.)
        self.assertEqual(buffer.counts()["pending"], 1)
        self.assertEqual(buffer.counts()["overwritten"], 499)
        self.assertEqual(buffer.take().payload, 499)

    def test_consumer_inflight_does_not_block_producer(self):
        buffer = LatestFrameBuffer()
        in_flight = threading.Event()
        finish = threading.Event()
        seen = []
        buffer.offer("first", 1.)
        def consumer():
            seen.append(buffer.take(timeout=1.).payload)
            in_flight.set()
            if finish.wait(1.):
                seen.append(buffer.take(timeout=1.).payload)
        worker = threading.Thread(target=consumer,daemon=True)
        worker.start()
        try:
            self.assertTrue(in_flight.wait(1.))
            for i in range(50):buffer.offer(i, float(i+2))
        finally:
            finish.set()
            worker.join(2.)
        self.assertFalse(worker.is_alive())
        self.assertEqual(seen, ["first",49])
        self.assertEqual(buffer.counts()["overwritten"],49)

    def test_close_discards_pending_and_rejects_new(self):
        buffer = LatestFrameBuffer()
        buffer.offer("pending",1.)
        buffer.close()
        self.assertTrue(buffer.closed)
        self.assertIsNone(buffer.take())
        self.assertEqual(buffer.offer("late",2.), (False,None))
        self.assertEqual(buffer.counts()["pending"],0)

    def test_close_wakes_waiting_consumer(self):
        buffer = LatestFrameBuffer()
        entered = threading.Event()
        result = []
        def wait():
            entered.set()
            result.append(buffer.take(timeout=None))
        worker = threading.Thread(target=wait,daemon=True)
        worker.start()
        self.assertTrue(entered.wait(1.))
        buffer.close()
        worker.join(1.)
        self.assertFalse(worker.is_alive())
        self.assertEqual(result,[None])

    def test_stamp_freshness_matches_existing_contract(self):
        self.assertTrue(valid_stamp(100.,100.7,1.))
        self.assertTrue(valid_stamp(100.,99.95,1.))
        self.assertFalse(valid_stamp(100.,101.01,1.))
        self.assertFalse(valid_stamp(100.,99.8,1.))
        self.assertFalse(valid_stamp(0.,0.,1.))
        self.assertFalse(valid_stamp(float("nan"),100.,1.))
        self.assertFalse(valid_stamp(100.,float("inf"),1.))

    def test_slow_inference_finishes_after_ttl(self):
        stamp=100.
        self.assertTrue(valid_stamp(stamp,100.2,1.))
        self.assertFalse(valid_stamp(stamp,101.5,1.))
