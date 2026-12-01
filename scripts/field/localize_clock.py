"""实机测量钟。输入为同板独立接收的原始 IMU 戳和本机单调时间，单位均为 ns。"""


class MeasurementClock:
    def __init__(self, timeout_ns):
        self.timeout_ns = timeout_ns
        self.last_stamp = self.last_arrival = self.reference = self.samples = 0
        self.fault = ''

    def now(self, mono):
        if not self.samples:
            return 0
        # 最近收到的原始 IMU 为基准。两条消息之间推进，断流时只推进至看门狗边界。
        return self.reference + min(self.timeout_ns, max(0, mono - self.last_arrival))

    def observe(self, stamp, mono):
        if self.fault:
            return
        if stamp <= 0:
            if self.samples:
                self.fault = 'invalid_imu_clock_restart_required'
            return
        if self.samples:
            ds = stamp - self.last_stamp
            dm = mono - self.last_arrival
            if ds < 0:
                self.fault = 'clock_rollback_restart_required'
                return
            if ds == 0:
                return
            if abs(ds - dm) > self.timeout_ns or self.now(mono) - stamp > self.timeout_ns:
                self.fault = 'imu_clock_discontinuity_restart_required'
                return
        self.reference = max(stamp, self.now(mono))
        self.last_stamp, self.last_arrival = stamp, mono
        self.samples += 1

    def status(self, mono):
        if self.fault:
            return self.fault
        if self.samples < 2:
            return 'waiting_for_live_imu_clock'
        if mono - self.last_arrival >= self.timeout_ns:
            return 'live_imu_clock_stopped'
        return 'running'
