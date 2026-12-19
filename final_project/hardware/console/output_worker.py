"""Serialize one actuator's I/O. A stop preempts queued work and stays pending until confirmed."""
import logging
import threading
import time
from collections import deque
from concurrent.futures import Future
from dataclasses import dataclass, field
from typing import Callable


LOG = logging.getLogger("lighting")


class Busy(ValueError):
    pass


class OutputFault(RuntimeError):
    """The worker has already revoked control and requested a global stop."""


class StopRequest:
    def __init__(self, through):
        self.through = through  # None is a global stop; no command can supersede it.
        self.done = threading.Event()
        self.superseded = False
        self.error = ""


@dataclass
class Command:
    seq: int
    action: Callable
    expires: float
    moves: bool
    result: Future = field(default_factory=Future)


class OutputWorker:
    def __init__(self, name, stop, state, on_fault, tick=None, close=None, initial_state=None):
        self.stop_output = stop
        self.read_state = state
        self.tick = tick
        self.on_fault = on_fault
        self.close_output = close
        self.sample = (float("-inf"), state() if initial_state is None else initial_state)
        self.wake = threading.Condition()
        self.commands = deque()
        self.stopping = None
        self.applied_seq = 0
        self.last_local_stop = None
        self.closed = False
        self.thread = threading.Thread(target=self.run, name=name, daemon=True)

    @property
    def state(self):
        return self.sample[1]

    def submit(self, seq, action, expires, moves):
        with self.wake:
            if self.closed or self.stopping:
                raise Busy("设备正在停止，请等待确认")
            job = Command(seq, action, expires, moves)
            self.commands.append(job)
            self.wake.notify()
            return job.result

    def request_stop(self, through=None):
        with self.wake:
            if self.stopping is not None and self.stopping.through is None:
                return self.stopping
            if through is not None:
                last = self.last_local_stop
                if through <= self.applied_seq or (last and through < last.through):
                    raise Busy("该设备已有更新的指令")
                if last and through == last.through:
                    return last
            if self.stopping is None:
                self.stopping = StopRequest(through)
            else:
                self.stopping.through = through
            self.last_local_stop = self.stopping if through is not None else None
            for _ in range(len(self.commands)):
                job = self.commands.popleft()
                if through is not None and job.seq > through:
                    self.commands.append(job)
                else:
                    job.result.set_exception(Busy("停止已取消排队的指令"))
            self.wake.notify()
            return self.stopping

    def apply(self, job):
        try:
            if time.monotonic() > job.expires:
                raise Busy("指令在设备队列中过期，请重新操作")
            job.action()
        except Exception as exc:
            if isinstance(exc, ValueError):
                job.result.set_exception(exc)
            else:
                self.on_fault(exc)
                job.result.set_exception(OutputFault("设备故障，已请求全部停止：" + str(exc)))
            return
        if job.moves:
            with self.wake:
                self.applied_seq = job.seq
                stop = self.stopping
                if stop and stop.through is not None and stop.through < job.seq:
                    # An older stop arrived during this newer, successfully applied movement.
                    stop.superseded = True
                    self.stopping = None
                    stop.done.set()
        job.result.set_result(None)

    def try_stop(self, request):
        try:
            # The UART owner confirms its zero write from a subsequent valid OI frame.
            if self.stop_output() is False:
                request.error = "等待零轮速遥测确认"
                return
        except Exception as exc:
            if request.error != str(exc):
                LOG.warning("%s stop: %s", self.thread.name, exc)
            request.error = str(exc) or type(exc).__name__
            return
        with self.wake:
            if request.through is None:
                self.applied_seq = 0  # All output from the old lease has been stopped.
                self.last_local_stop = None
            self.stopping = None
            request.done.set()

    def run(self):
        before = time.monotonic()
        next_state = 0.
        while True:
            with self.wake:
                if not (self.stopping or self.commands or self.closed):
                    self.wake.wait(.025)
                if self.closed and not self.stopping:
                    break
                stop = self.stopping
                job = self.commands.popleft() if self.commands and not stop else None
            if stop:
                self.try_stop(stop)
            elif job:
                self.apply(job)
            now = time.monotonic()
            try:
                if self.stopping is None and self.tick:
                    self.tick(now, min(.10, now-before))
                if now >= next_state or stop or job:
                    self.sample = (now, self.read_state())
                    next_state = now + .10
            except Exception as exc:
                self.on_fault(exc)
            before = now
            if stop and not stop.done.is_set():
                with self.wake:
                    self.wake.wait(.05)
        if self.close_output:
            try:
                self.close_output()
            except Exception:
                LOG.exception("%s shutdown", self.thread.name)

    def close(self):
        with self.wake:
            self.closed = True
            self.wake.notify()
