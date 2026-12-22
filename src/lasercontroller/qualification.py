"""Bounded session measurements. No network access, file IO or output controls."""


class Report:
    """One session, retained through stop and input loss. All times use the host clock."""

    def __init__(self, mode, rate, now, queue_target):
        self.mode = mode
        self.rate = rate
        self.window = queue_target/rate
        self.long_ticks = 0
        self.start = self.last_tick = self.last_info = now
        self.stream_start = self.last_data = self.end = None
        self.next_update = now
        self.result = 'Running'
        self.reason = ''
        self.final_queue = self.final_feedback_ms = None
        self.last_phase = 'Connecting'
        self.identity = None
        self.info_count = self.accepted = self.unmatched = self.skipped = 0
        self.late_packets = self.late_skipped = 0
        self.skip_runs = self.longest_skip = 0
        self.info_queries = self.packets = self.samples = self.drawings = 0
        self.max_tick = self.max_info = self.max_data = 0.
        self.thermal = self.busy = self.empty = self.errors = 0
        self.min_queue = self.max_queue = self.max_temperature = None

    def tick(self, now):
        self.long_ticks += now-self.last_tick >= self.window
        self.max_tick = max(self.max_tick, now-self.last_tick)
        self.last_tick = now
        self.max_info = max(self.max_info, now-self.last_info)
        if self.last_data is not None:
            self.max_data = max(self.max_data, now-self.last_data)

    def information(self, info, now, phase):
        self.info_count += 1
        self.last_info = now
        if self.identity is None:
            self.identity = info
        if self.max_temperature is None or info.temperature > self.max_temperature:
            self.max_temperature = info.temperature
        self.thermal += bool(info.flags & 12)
        if info.firmware >= (2, 2):
            self.errors += info.flags >> 4
        if phase in ('Connecting', 'Monitoring'):
            self.busy += bool(info.output or info.free != info.capacity)
        elif phase == 'Streaming' and self.packets:
            self.empty += info.free == info.capacity

    def streaming(self, now):
        self.stream_start = self.last_data = now

    def feedback(self, now, skipped):
        self.last_data = now
        self.accepted += 1
        self.skipped += skipped
        self.skip_runs += skipped > 1
        self.longest_skip = max(self.longest_skip, skipped)

    def update(self, phase, packets, samples, drawings, depth):
        self.last_phase = phase
        self.packets, self.samples, self.drawings = packets, samples, drawings
        if packets:
            if self.min_queue is None or depth < self.min_queue:
                self.min_queue = depth
            if self.max_queue is None or depth > self.max_queue:
                self.max_queue = depth

    def finish(self, now, reason, failed):
        self.tick(now)
        self.end = now
        self.result = 'Fault' if failed else 'Stopped'
        self.reason = reason

    def rows(self, now):
        instant = now if self.end is None else self.end
        elapsed = instant - self.start
        duration = 0 if self.stream_start is None else instant - self.stream_start
        d = self.identity
        network = self.mode != 'simulate'
        data = network and self.stream_start is not None
        # Keep absent measurements distinct from a measured zero. Do not persist IP or MAC.
        values = {
            'mode': self.mode, 'result': self.result, 'reason': self.reason or None,
            'last_phase': self.last_phase, 'seconds': round(elapsed, 3),
            'stream_seconds': round(duration, 3), 'requested_pps': self.rate,
            'model': d.model if d else None, 'firmware': '%d.%d' % d.firmware if d else None,
            'network_code': d.network if d else None, 'capacity': d.capacity if d else None,
            'info_queries': self.info_queries if network else None,
            'info_replies': self.info_count if network else None,
            'max_info_gap_ms': round(1000*self.max_info, 2) if network else None,
            'max_tick_gap_ms': round(1000*self.max_tick, 2),
            'target_queue_ms': round(1000*self.window, 2) if network else None,
            'ticks_over_target': self.long_ticks if network else None,
            'max_feedback_gap_ms': round(1000*self.max_data, 2) if data else None,
            'feedback_accepted': self.accepted if data else None,
            'feedback_skipped': self.skipped if data else None,
            'skips_in_a_row': self.skip_runs if data else None,
            'longest_skip': self.longest_skip if data else None,
            'late_burst_packets': self.late_packets if data else None,
            'late_burst_skipped': self.late_skipped if data else None,
            'feedback_unmatched': self.unmatched if network else None,
            'packets_sent': self.packets, 'samples_sent': self.samples, 'drawings_sent': self.drawings,
            'host_pps': round(self.samples/duration, 1) if duration > 0 else None,
            'min_post_send_samples': self.min_queue, 'max_post_send_samples': self.max_queue,
            'busy_monitor_reports': self.busy if d else None,
            'empty_stream_reports': self.empty if data else None,
            'device_error_sum': self.errors if d and d.firmware >= (2, 2) else None,
            'peak_temperature_c': self.max_temperature, 'thermal_reports': self.thermal if d else None,
        }
        return tuple((key, '—' if value is None else str(value)) for key, value in values.items())
