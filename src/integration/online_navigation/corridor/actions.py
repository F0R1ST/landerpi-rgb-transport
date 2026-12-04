"""Nonblocking Nav2 ownership, including replacement and cancel-before-accept."""


class NavigationAction:
    def __init__(self, client, goal_timeout, cancel_timeout):
        self.client = client
        self.goal_timeout, self.cancel_timeout = goal_timeout, cancel_timeout
        self.error = None
        self.cancel_started = None
        self._result = None
        self._goals = {}
        self._current = 0
        self._now = 0.0

    @property
    def idle(self):
        # A cancel acknowledgement is insufficient: all results must be terminal.
        return not self._goals

    @property
    def active(self):
        return (self.error is None and self.cancel_started is None and self._current in self._goals and
                any(g['handle'] is not None for g in self._goals.values()))

    @property
    def state(self):
        if self.idle:
            return 'IDLE'
        if self.cancel_started is not None or self.error:
            return 'CANCELING'
        return 'ACTIVE' if self.active else 'PENDING'

    @property
    def can_replace(self):
        return self.active and len(self._goals) == 1 and self._current in self._goals

    def send(self, goal, now):
        if not self.idle or self.error or not self.client.server_is_ready():
            return False
        self.cancel_started, self._result = None, None
        return self._send(goal, now)

    def replace(self, goal, now):
        if not self.can_replace or not self.client.server_is_ready():
            return False
        # Nav2 preempts when it accepts the new goal. Track both until terminal.
        self._goals[self._current]['superseded_at'] = now
        return self._send(goal, now)

    def _send(self, goal, now):
        self._now = now
        self._current += 1
        token = self._current
        self._goals[token] = dict(handle=None, started=now, superseded_at=None, cancel_sent=False)
        try:
            self.client.send_goal_async(goal).add_done_callback(
                lambda future: self._accepted(token, future))
        except Exception as exc:
            # Transport failure cannot prove the request did not reach Nav2.
            self.error = 'send_goal_failed: ' + str(exc)
            self.cancel(now)
        return self.error is None

    def _accepted(self, token, future):
        try:
            handle = future.result()
            record = self._goals[token]
            if not handle.accepted:
                del self._goals[token]
                if token == self._current:
                    self._result = 'REJECTED'
                    if self._goals:
                        self.error = 'replacement_rejected'
                        self.cancel(self._now)
                return
            record['handle'] = handle
            handle.get_result_async().add_done_callback(lambda result: self._finished(token, result))
            if token in self._goals and (self.cancel_started is not None or self.error):
                self._send_cancel(token)
        except Exception as exc:
            self.error = 'goal_accept_failed: ' + str(exc)
            self.cancel(self._now)

    def _finished(self, token, future):
        try:
            status = future.result().status
            if status not in (4, 5, 6):
                raise ValueError('nonterminal_action_result')
            del self._goals[token]
            # Superseded results never finish or fail the new goal.
            if token == self._current:
                self._result = {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'FAILED'}[status]
        except Exception as exc:
            self.error = 'goal_result_failed: ' + str(exc)
            self.cancel(self._now)

    def _send_cancel(self, token):
        record = self._goals[token]
        if record['handle'] is None or record['cancel_sent']:
            return
        record['cancel_sent'] = True
        try:
            record['handle'].cancel_goal_async().add_done_callback(self._cancel_response)
        except Exception as exc:
            self.error = 'cancel_failed: ' + str(exc)

    def _cancel_response(self, future):
        try:
            future.result()
        except Exception as exc:
            self.error = 'cancel_response_failed: ' + str(exc)

    def cancel(self, now):
        self._now = now
        if self.idle:
            return
        if self.cancel_started is None:
            self.cancel_started = now
        for token in list(self._goals):
            if token in self._goals:
                self._send_cancel(token)

    def tick(self, now):
        self._now = now
        if self.idle:
            return
        if self.cancel_started is None:
            if any(now - g['started'] > self.goal_timeout for g in self._goals.values()):
                self.error = 'navigation_timeout'
                self.cancel(now)
            elif any(g['superseded_at'] is not None and
                     now - g['superseded_at'] > self.cancel_timeout for g in self._goals.values()):
                self.error = 'navigation_preemption_timeout'
                self.cancel(now)
        if self.cancel_started is not None and now - self.cancel_started > self.cancel_timeout:
            self.error = 'navigation_cancel_timeout'

    def take_result(self):
        if not self.idle:
            return None
        result, self._result = self._result, None
        return result
