# Copyright 2026 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import threading
import time
import uuid

from bond.msg import Status
from bondpy.bondpy import Bond
import pytest
import rclpy
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor

TOPIC = 'test_peer_identity_py'


@pytest.fixture
def node():
    context = rclpy.Context()
    rclpy.init(context=context)
    node = rclpy.create_node('test_peer_identity_py', context=context)
    executor = MultiThreadedExecutor(context=context)
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        yield node
    finally:
        executor.shutdown()
        rclpy.shutdown(context=context)
        thread.join(timeout=5)


class Counter:

    def __init__(self):
        self.formed = 0
        self.broken = 0

    def on_formed(self):
        self.formed += 1

    def on_broken(self):
        self.broken += 1


class FakeSister:
    """Publishes Status for one sister instance, standing in for another process."""

    def __init__(self, node, bond_id, start_ns, active=True):
        self.pub = node.create_publisher(Status, TOPIC, 5)
        self.msg = Status()
        self.msg.id = bond_id
        self.msg.instance_id = str(uuid.uuid4())
        self.msg.instance_start_ns = start_ns
        self.msg.heartbeat_timeout = 4.0
        self.msg.heartbeat_period = 0.1
        self.active = active
        self.running = True
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        while self.running:
            self.msg.active = self.active
            self.pub.publish(self.msg)
            time.sleep(0.1)

    def stop(self):
        self.running = False
        self.thread.join()


def make_bond(node, bond_id, counter, reform):
    bond = Bond(node, TOPIC, bond_id,
                on_broken=counter.on_broken, on_formed=counter.on_formed)
    bond.set_reform_on_restart(reform)
    return bond


def test_stale_dying_instance_not_adopted(node):
    bond_id = str(uuid.uuid4())
    a = make_bond(node, bond_id, Counter(), False)
    a.start()

    stale = FakeSister(node, bond_id, time.time_ns() - 10**9, active=False)
    time.sleep(0.5)
    assert not a.is_broken()

    current = FakeSister(node, bond_id, time.time_ns())
    assert a.wait_until_formed(timeout=Duration(seconds=3))
    assert not a.is_broken()
    stale.stop()
    current.stop()
    a.shutdown()


def test_older_instance_ignored(node):
    bond_id = str(uuid.uuid4())
    counter = Counter()
    a = make_bond(node, bond_id, counter, True)
    a.start()

    current = FakeSister(node, bond_id, time.time_ns())
    assert a.wait_until_formed(timeout=Duration(seconds=3))

    stale = FakeSister(node, bond_id, time.time_ns() - 10**9, active=False)
    time.sleep(1.0)
    assert not a.is_broken()
    assert counter.broken == 0
    stale.stop()
    current.stop()
    a.shutdown()


def test_reform_after_sister_recreated(node):
    bond_id = str(uuid.uuid4())
    counter = Counter()
    a = make_bond(node, bond_id, counter, True)
    a.start()

    b = Bond(node, TOPIC, bond_id)
    b.start()
    assert a.wait_until_formed(timeout=Duration(seconds=3))
    b.shutdown()
    assert a.wait_until_broken(timeout=Duration(seconds=3))

    b = Bond(node, TOPIC, bond_id)
    b.start()
    assert b.wait_until_formed(timeout=Duration(seconds=3))
    assert a.wait_until_formed(timeout=Duration(seconds=3))
    time.sleep(0.5)
    assert not a.is_broken()
    assert counter.broken == 1
    assert counter.formed == 2
    b.shutdown()
    a.shutdown()


def test_no_reform_by_default(node):
    bond_id = str(uuid.uuid4())
    counter = Counter()
    a = make_bond(node, bond_id, counter, False)
    a.start()

    first = FakeSister(node, bond_id, time.time_ns())
    assert a.wait_until_formed(timeout=Duration(seconds=3))
    first.active = False
    assert a.wait_until_broken(timeout=Duration(seconds=3))
    first.stop()

    second = FakeSister(node, bond_id, time.time_ns())
    time.sleep(1.0)
    assert a.is_broken()
    assert counter.formed == 1
    second.stop()
    a.shutdown()
