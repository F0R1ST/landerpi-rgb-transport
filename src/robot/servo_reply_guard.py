"""Candidate bus-servo reply matching; no hardware, ROS, or actuator imports.

This module is NOT installed in the factory controller. A timeout is latched:
the protocol has no transaction ID, so a late reply to a repeated identical
request cannot be distinguished reliably from the next response.
"""
import queue
import struct
import threading
import time


class ServoReplyError(RuntimeError):
    pass


class ServoReplyGuard:
    def __init__(self, replies, send, timeout=1.0, lock=None):
        if timeout <= 0:
            raise ValueError('timeout must be positive')
        self.replies = replies
        self.send = send
        self.timeout = timeout
        self.lock = lock if lock is not None else threading.Lock()
        self.faulted = False

    def request(self, servo_id, command, format_string):
        broadcast_id_query = servo_id == 254 and command == 0x12
        if not (0 <= servo_id < 254 or broadcast_id_query):
            raise ValueError('unsupported servo address')
        with self.lock:
            if self.faulted:
                raise ServoReplyError('latched after timeout; controlled recovery required')
            # Discard queued old replies before sending a new request.
            while True:
                try:
                    self.replies.get_nowait()
                except queue.Empty:
                    break
            try:
                self.send(command, servo_id)
            except Exception:
                self.faulted = True
                raise
            deadline = time.monotonic() + self.timeout
            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    self.faulted = True
                    raise ServoReplyError('reply timeout; channel latched')
                try:
                    data = self.replies.get(timeout=remaining)
                except queue.Empty:
                    self.faulted = True
                    raise ServoReplyError('reply timeout; channel latched')
                if len(data) < 2 or (data[0] != servo_id and not broadcast_id_query) or data[1] != command:
                    continue
                try:
                    response_id, response_cmd, status, *info = struct.unpack(format_string, data)
                except struct.error as exc:
                    self.faulted = True
                    raise ServoReplyError('malformed matching reply; channel latched') from exc
                if status != 0:
                    raise ServoReplyError(f'servo {response_id} returned status {status}')
                return info
