"""实机测量钟。输入为同板独立接收的原始 IMU 戳和本机单调时间，单位均为 ns。"""


class MeasurementClock:
    def __init__(self, timeout_ns, phase_tolerance_ns):
        self.timeout_ns = timeout_ns
        self.phase_tolerance_ns = phase_tolerance_ns
        self.last_stamp = self.last_arrival = self.reference = self.samples = 0
        self.locked = False
        self.window_start = None
        self.phase_low = self.phase_high = None
        self.warmup_resets = 0
        self.last_delta_stamp = self.last_delta_arrival = None
        self.input_stamp = self.input_arrival = 0
        self.fault = ''

    def now(self, mono):
        if not self.locked:
            return 0
        # 最近收到的原始 IMU 为基准。两条消息之间推进，断流时只推进至看门狗边界。
        return self.reference + min(self.timeout_ns, max(0, mono - self.last_arrival))

    def observe(self, stamp, mono):
        if self.fault:
            return
        self.input_stamp, self.input_arrival = stamp, mono
        if stamp <= 0:
            if self.samples:
                self.fault = 'invalid_imu_clock_restart_required'
            return
        if self.samples:
            ds = stamp - self.last_stamp
            dm = mono - self.last_arrival
            self.last_delta_stamp, self.last_delta_arrival = ds, dm
            if ds < 0:
                self.fault = 'clock_rollback_restart_required'
                return
            if ds == 0:
                return
            if self.locked and (abs(ds - dm) > self.timeout_ns or self.now(mono) - stamp > self.timeout_ns):
                self.fault = 'imu_clock_discontinuity_restart_required'
                return
        if not self.locked:
            # On driver startup, seconds of buffered IMUs can arrive in milliseconds.
            # Publish no timeline until a full watchdog interval advances at live pace.
            phase = stamp - mono
            if (self.window_start is None or mono - self.last_arrival >= self.timeout_ns or
                    max(self.phase_high, phase) - min(self.phase_low, phase) > self.phase_tolerance_ns):
                self.warmup_resets += int(self.window_start is not None)
                self.window_start = mono
                self.phase_low = self.phase_high = phase
            else:
                self.phase_low = min(self.phase_low, phase)
                self.phase_high = max(self.phase_high, phase)
            if mono - self.window_start >= self.timeout_ns:
                self.reference = stamp
                self.locked = True
        else:
            self.reference = max(stamp, self.now(mono))
        self.last_stamp, self.last_arrival = stamp, mono
        self.samples += 1

    def status(self, mono):
        if self.fault:
            return self.fault
        if not self.samples:
            return 'waiting_for_live_imu_clock'
        if mono - self.last_arrival >= self.timeout_ns:
            return 'live_imu_clock_stopped'
        return 'running' if self.locked else 'synchronizing_live_imu_clock'

    def diagnostic(self):
        return dict(locked=self.locked, samples=self.samples, warmup_resets=self.warmup_resets,
                    imu_stamp_ns=self.input_stamp, arrival_ns=self.input_arrival,
                    stamp_delta_ns=self.last_delta_stamp, arrival_delta_ns=self.last_delta_arrival,
                    stable_window_start_ns=self.window_start, phase_low_ns=self.phase_low,
                    phase_high_ns=self.phase_high)
