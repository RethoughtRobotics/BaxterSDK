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

"""Executor-safe ROS 2 synchronization primitives and weak-reference signals."""

from __future__ import annotations

import errno
import inspect
import threading
import time
from typing import Any, Callable
from weakref import WeakKeyDictionary, WeakSet

import rclpy
from rclpy.callback_groups import CallbackGroup
from rclpy.node import Node
from rclpy.task import Future


class Signal:
    """Lightweight weak-reference signal for state-change callbacks."""

    def __init__(self) -> None:
        self._functions: WeakSet[Callable[..., Any]] = WeakSet()
        self._methods: WeakKeyDictionary[Any, set[Callable[..., Any]]] = WeakKeyDictionary()

    def __call__(self, *args: Any, **kwargs: Any) -> None:
        """Invoke all connected callbacks with the given arguments."""
        for fn in list(self._functions):
            fn(*args, **kwargs)
        for obj, functions in list(self._methods.items()):
            for fn in list(functions):
                fn(obj, *args, **kwargs)

    def connect(self, slot: Callable[..., Any]) -> None:
        """Register a function or bound method callback."""
        if inspect.ismethod(slot):
            if slot.__self__ not in self._methods:
                self._methods[slot.__self__] = set()
            self._methods[slot.__self__].add(slot.__func__)
        else:
            self._functions.add(slot)

    def disconnect(self, slot: Callable[..., Any]) -> None:
        """Unregister a previously connected callback."""
        if inspect.ismethod(slot):
            if slot.__self__ in self._methods:
                self._methods[slot.__self__].discard(slot.__func__)
        else:
            self._functions.discard(slot)


def sleep_ros(
    node: Node,
    seconds: float,
    callback_group: CallbackGroup | None = None,
) -> None:
    """
    Sleep ``seconds`` on the node's ROS clock without deadlocking executors.

    Uses ``rclpy.spin_until_future_complete`` with a one-shot timer when ``node``
    is not attached to an executor, or wakes a ``threading.Event`` from a timer
    when an executor is already spinning ``node``.
    """
    if seconds <= 0.0 or not rclpy.ok():
        return
    if getattr(node, 'executor', None) is None:
        done: Future = Future()
        timer = node.create_timer(
            seconds,
            lambda: None if done.done() else done.set_result(None),
            callback_group=callback_group,
        )
        try:
            rclpy.spin_until_future_complete(node, done, timeout_sec=seconds * 2.0 + 0.1)
        finally:
            node.destroy_timer(timer)
        return

    woke = threading.Event()
    timer = node.create_timer(seconds, woke.set, callback_group=callback_group)
    try:
        woke.wait(timeout=seconds * 2.0 + 0.1)
    finally:
        node.destroy_timer(timer)


def wait_for(
    node: Node,
    test: Callable[[], bool],
    timeout: float = 1.0,
    raise_on_error: bool = True,
    rate: float = 100.0,
    timeout_msg: str = 'timeout expired',
    body: Callable[[], Any] | None = None,
    callback_group: CallbackGroup | None = None,
) -> bool:
    """
    Wait until ``test()`` evaluates true using ROS timers instead of ``spin_once``.

    When ``node`` is attached to an active executor, drives checks on a timer
    and waits on a ``threading.Event``; otherwise resolves a ``Future`` with
    ``rclpy.spin_until_future_complete``.
    """
    if test():
        return True
    if not rclpy.ok():
        if raise_on_error:
            raise OSError(errno.ESHUTDOWN, 'ROS Shutdown')
        return False

    interval = 1.0 / rate
    notimeout = (timeout < 0.0) or timeout == float('inf')
    deadline = None if notimeout else time.monotonic() + timeout
    wait_guard = None if notimeout else timeout + max(0.5, interval * 5.0)
    result: dict[str, Any] = {'ok': False, 'err': None}

    def evaluate(is_done: Callable[[], bool], mark_done: Callable[[bool], None]) -> None:
        if is_done():
            return
        if not rclpy.ok():
            result['err'] = OSError(errno.ESHUTDOWN, 'ROS Shutdown')
            mark_done(False)
            return
        if test():
            result['ok'] = True
            mark_done(True)
            return
        if deadline is not None and time.monotonic() > deadline:
            result['err'] = OSError(errno.ETIMEDOUT, timeout_msg)
            mark_done(False)
            return
        if callable(body):
            body()

    def check_uncompleted(timed_out_if_incomplete: bool) -> None:
        if result['err'] is not None or result['ok']:
            return
        if not rclpy.ok():
            result['err'] = OSError(errno.ESHUTDOWN, 'ROS Shutdown')
        elif test():
            result['ok'] = True
        elif timed_out_if_incomplete or (deadline is not None and time.monotonic() >= deadline):
            result['err'] = OSError(errno.ETIMEDOUT, timeout_msg)

    if getattr(node, 'executor', None) is None:
        done: Future = Future()
        timer = node.create_timer(
            interval,
            lambda: evaluate(done.done, done.set_result),
            callback_group=callback_group,
        )
        try:
            evaluate(done.done, done.set_result)
            if not done.done():
                rclpy.spin_until_future_complete(node, done, timeout_sec=wait_guard)
        finally:
            node.destroy_timer(timer)
        if not done.done():
            check_uncompleted(timed_out_if_incomplete=False)
    else:
        woke = threading.Event()
        timer = node.create_timer(
            interval,
            lambda: evaluate(woke.is_set, lambda _ok: woke.set()),
            callback_group=callback_group,
        )
        try:
            evaluate(woke.is_set, lambda _ok: woke.set())
            if not woke.is_set():
                woke.wait(timeout=wait_guard)
        finally:
            node.destroy_timer(timer)
        if not woke.is_set():
            check_uncompleted(timed_out_if_incomplete=True)

    err = result['err']
    if err is not None:
        if raise_on_error:
            raise err
        if getattr(err, 'errno', None) == errno.ETIMEDOUT:
            node.get_logger().warning(timeout_msg)
        return False
    return bool(result['ok'])
