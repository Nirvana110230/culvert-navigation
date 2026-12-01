import unittest

from localize_clock import MeasurementClock

MS = 1_000_000
STAMP = 1_590_192_437_549_490_620
START = 440_000_000_000


class FieldClockTest(unittest.TestCase):
    def setUp(self):
        self.clock = MeasurementClock(750 * MS, 100 * MS)

    def feed(self, stamp_ms, arrival_ms):
        t = START + round(arrival_ms * MS)
        self.clock.observe(STAMP + round(stamp_ms * MS), t)
        return self.clock.status(t)

    def lock(self):
        for t in range(0, 901, 5):
            self.feed(t,t)
        self.assertEqual(self.clock.status(START + 900 * MS), 'running')

    def test_buffered_start_then_stable_live_data(self):
        for n in range(281):
            self.feed(n*5,n*0.18)
        self.feed(2285.697,55.8)
        self.assertFalse(self.clock.fault)
        self.assertEqual(self.clock.now(START+56*MS),0)
        for n in range(1,201):
            self.feed(2285.697+n*5,55.8+n*5)
        self.assertEqual(self.clock.status(START+1056*MS),'running')
        self.assertGreater(self.clock.warmup_resets,0)

    def test_silence_and_true_forward_discontinuity(self):
        self.lock()
        self.assertEqual(self.clock.status(START+1650*MS),'live_imu_clock_stopped')
        self.assertEqual(self.clock.now(START+3000*MS), STAMP+1650*MS)
        self.assertEqual(self.feed(1900,1900),'running')
        self.assertEqual(self.feed(2800,1905),'imu_clock_discontinuity_restart_required')
        self.assertEqual(self.feed(2805,1910),'imu_clock_discontinuity_restart_required')

    def test_rollback_and_zero(self):
        self.feed(0,0)
        self.assertEqual(self.feed(-1,5),'clock_rollback_restart_required')
        self.setUp()
        self.lock()
        self.clock.observe(0, START+905*MS)
        self.assertEqual(self.clock.fault,'invalid_imu_clock_restart_required')

    def test_duplicates_do_not_refresh_or_establish_clock(self):
        for t in range(0,2000,5):
            self.feed(0,t)
        self.assertEqual(self.clock.now(START+2000*MS),0)
        self.assertNotEqual(self.clock.status(START+2000*MS),'running')


if __name__=='__main__':
    unittest.main()
