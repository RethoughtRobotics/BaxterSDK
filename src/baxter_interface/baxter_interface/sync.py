# Copyright (c) 2013-2015, Rethink Robotics
# Copyright (c) 2026, Andnet DeBoer
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
# 1. Redistributions of source code must retain the above copyright notice,
#    this list of conditions and the following disclaimer.
# 2. Redistributions in binary form must reproduce the above copyright notice,
#    this list of conditions and the following disclaimer in the
#    documentation and/or other materials provided with the distribution.
# 3. Neither the name of the Rethink Robotics nor the names of its
#    contributors may be used to endorse or promote products derived from
#    this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

"""Event-driven ROS 2 synchronization, async timers, and weak-reference signals."""

from __future__ import annotations

import errno
import inspect
import threading
import time
from typing import Any, Callable, TYPE_CHECKING
from weakref import WeakKeyDictionary, WeakSet

import rclpy
from rclpy.callback_groups import CallbackGroup
from rclpy.node import Node
from rclpy.task import Future

if TYPE_CHECKING:
    from rclpy.executors import Executor


class Signal:
    """Weak-reference callback dispatcher for component state-change events."""

    def __init__(self) -> None:
        self._functions: WeakSet[Callable[..., Any]] = WeakSet()
        self._methods: WeakKeyDictionary[Any, set[Callable[..., Any]]] = WeakKeyDictionary()

    def __call__(self, *args: Any, **kwargs: Any) -> None:
        """Invoke all connected callbacks."""
        for fn in list(self._functions):
            fn(*args, **kwargs)
        for obj, functions in list(self._methods.items()):
            for fn in list(functions):
                fn(obj, *args, **kwargs)

    def connect(self, slot: Callable[..., Any]) -> None:
        """Register a function or bound method callback."""
        if inspect.ismethod(slot):
            self._methods.setdefault(slot.__self__, set()).add(slot.__func__)
        else:
            self._functions.add(slot)

    def disconnect(self, slot: Callable[..., Any]) -> None:
        """Unregister a previously connected callback."""
        if inspect.ismethod(slot):
            if slot.__self__ in self._methods:
                self._methods[slot.__self__].discard(slot.__func__)
        else:
            self._functions.discard(slot)


def _active_executor(node: Node) -> Executor | None:
    """Return the executor currently managing ``node``, ignoring stale references."""
    executor = getattr(node, 'executor', None)
    if executor is None or node not in executor.get_nodes():
        return None
    return executor


def _is_spinning_remotely(node: Node) -> bool:
    """Return True when another thread is actively spinning ``node``'s executor."""
    executor = _active_executor(node)
    return executor is not None and bool(executor.is_spinning)


def _spin_until(node: Node, future: Future, timeout: float | None) -> None:
    """Spin ``node`` until ``future`` finishes without leaving a stale executor."""
    executor = _active_executor(node)
    if executor is not None:
        executor.spin_until_future_complete(future, timeout_sec=timeout)
        return
    try:
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    finally:
        # rclpy removes node from global_executor._nodes on exit but leaves node.executor set.
        stale = getattr(node, 'executor', None)
        if stale is not None and node not in stale.get_nodes():
            node.executor = None


class ReadyFlag:
    """Event/Future latch triggered directly by subscription callbacks without polling."""

    def __init__(self) -> None:
        self._event = threading.Event()
        self._future: Future | None = None
        self._lock = threading.Lock()

    def is_set(self) -> bool:
        """Return True once triggered."""
        return self._event.is_set()

    def trigger(self) -> None:
        """Mark ready and wake any Future or Event waiter immediately."""
        with self._lock:
            self._event.set()
            if self._future is not None and not self._future.done():
                self._future.set_result(True)

    def await_once(self, node: Node, timeout: float) -> bool:
        """Block cleanly until trigger() runs or timeout expires without polling."""
        if self._event.is_set():
            return True
        notimeout = timeout < 0.0 or timeout == float('inf')
        sec = None if notimeout else timeout
        if not _is_spinning_remotely(node):
            with self._lock:
                if self._event.is_set():
                    return True
                done: Future = Future()
                self._future = done
            try:
                _spin_until(node, done, sec)
            finally:
                with self._lock:
                    self._future = None
            return self._event.is_set()
        return self._event.wait(timeout=sec)


def wait_ready(
    node: Node,
    ready: ReadyFlag,
    timeout: float = 2.0,
    timeout_msg: str = 'timeout expired',
    raise_on_error: bool = True,
) -> bool:
    """Wait event-driven until subscription callback sets ``ready``."""
    if ready.is_set():
        return True
    if not rclpy.ok():
        if raise_on_error:
            raise OSError(errno.ESHUTDOWN, 'ROS Shutdown')
        return False
    if ready.await_once(node, timeout):
        return True
    if not rclpy.ok():
        if raise_on_error:
            raise OSError(errno.ESHUTDOWN, 'ROS Shutdown')
        return False
    if raise_on_error:
        raise OSError(errno.ETIMEDOUT, timeout_msg)
    node.get_logger().warning(timeout_msg)
    return False


def stream_until(
    node: Node,
    test: Callable[[], bool],
    timeout: float = 1.0,
    raise_on_error: bool = True,
    rate: float = 100.0,
    timeout_msg: str = 'timeout expired',
    body: Callable[[], Any] | None = None,
    callback_group: CallbackGroup | None = None,
) -> bool:
    """Stream periodic commands on a ROS timer until ``test()`` succeeds or times out."""
    if test():
        return True
    if not rclpy.ok():
        if raise_on_error:
            raise OSError(errno.ESHUTDOWN, 'ROS Shutdown')
        return False

    interval = 1.0 / rate
    notimeout = timeout < 0.0 or timeout == float('inf')
    deadline = None if notimeout else time.monotonic() + timeout
    wait_guard = None if notimeout else timeout + max(0.5, interval * 5.0)
    state: dict[str, Any] = {'ok': False, 'err': None}
    woke = threading.Event()
    done: Future | None = None if _is_spinning_remotely(node) else Future()

    def complete(ok: bool, err: OSError | None = None) -> None:
        state['ok'], state['err'] = ok, err
        woke.set()
        if done is not None and not done.done():
            done.set_result(ok)

    def on_tick() -> None:
        if woke.is_set():
            return
        if not rclpy.ok():
            complete(False, OSError(errno.ESHUTDOWN, 'ROS Shutdown'))
        elif test():
            complete(True)
        elif deadline is not None and time.monotonic() > deadline:
            complete(False, OSError(errno.ETIMEDOUT, timeout_msg))
        elif callable(body):
            body()

    timer = node.create_timer(interval, on_tick, callback_group=callback_group)
    try:
        on_tick()
        if not woke.is_set():
            if done is not None:
                _spin_until(node, done, wait_guard)
            else:
                woke.wait(timeout=wait_guard)
    finally:
        node.destroy_timer(timer)

    if not woke.is_set() and state['err'] is None:
        if not rclpy.ok():
            state['err'] = OSError(errno.ESHUTDOWN, 'ROS Shutdown')
        elif test():
            state['ok'] = True
        elif deadline is not None and time.monotonic() >= deadline:
            state['err'] = OSError(errno.ETIMEDOUT, timeout_msg)

    if state['err'] is not None:
        if raise_on_error:
            raise state['err']
        if getattr(state['err'], 'errno', None) == errno.ETIMEDOUT:
            node.get_logger().warning(timeout_msg)
        return False
    return bool(state['ok'])


async def run_timer(
    node: Node,
    period: float,
    step: Callable[[], bool],
    callback_group: CallbackGroup | None = None,
) -> None:
    """Run ``step()`` on a ROS timer in an async callback until ``step()`` returns False."""
    done: Future = Future()

    def on_tick() -> None:
        if not done.done() and (not rclpy.ok() or not step()):
            done.set_result(None)

    timer = node.create_timer(period, on_tick, callback_group=callback_group)
    try:
        on_tick()
        if not done.done():
            await done
    finally:
        node.destroy_timer(timer)
