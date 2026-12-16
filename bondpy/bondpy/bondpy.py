# Copyright 2009 Willow Garage, Inc.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the Willow Garage, Inc. nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

# \author Stuart Glaser

import threading
import time
import uuid

from bond.msg import Constants, Status
from bondpy.BondSM_sm import BondSM_sm, SM

import rclpy
from rclpy.duration import Duration
from rclpy.exceptions import ParameterAlreadyDeclaredException


def duration_to_sec(duration):
    # Dividing by 1e9 may be lossy but it was done like this in ROS1
    return float(duration.nanoseconds) / 1e9


def as_ros_duration(d):
    if not isinstance(d, Duration):
        return Duration(seconds=d)
    return d


def as_float_duration(d):
    if isinstance(d, Duration):
        return duration_to_sec(d)
    return d


# Internal use only
class Timeout:

    def __init__(self, duration, on_timeout=None):
        self.duration = duration
        self.timer = threading.Timer(0, self._on_timer)
        self.timer.daemon = True
        self.deadline = time.time()
        self.on_timeout = on_timeout

    def reset(self):
        self.timer.cancel()
        self.timer = threading.Timer(duration_to_sec(self.duration), self._on_timer)
        self.timer.daemon = True
        self.timer.start()
        self.deadline = time.time() + duration_to_sec(self.duration)
        return self

    def cancel(self):
        self.timer.cancel()

    def left(self):
        return max(Duration(seconds=0), Duration(seconds=self.deadline - time.time()))

    def _on_timer(self):
        if self.on_timeout:
            self.on_timeout()


# \brief Forms a bond to monitor another process.
#
# The Bond class implements a bond, allowing you to monitor another
# process and be notified when it dies.  In turn, it will be notified
# when you die.
class Bond(object):
    # \brief Constructs a bond, but does not connect.
    #
    # \param topic The topic used to exchange the bond status messages.
    # \param bond_id The ID of the bond, which should match the ID used on
    #           the sister's end
    # \param on_broken callback that will be called when the bond is broken.
    # \param on_formed callback that will be called when the bond is formed.
    def __init__(self, node, topic, bond_id, on_broken=None, on_formed=None):
        self.__started = False
        self.topic = topic
        self.id = bond_id
        self.node = node
        self.instance_id = str(uuid.uuid4())
        self.sister_instance_id = None
        # Wall-clock creation time, so a sister can tell us from a stale instance
        self.instance_start_ns = time.time_ns()
        self.sister_start_ns = 0
        self.reform_on_restart = False
        self.broken_locally = False
        self.on_broken = on_broken
        self.on_formed = on_formed
        self.is_shutdown = False
        self.sister_died_first = False
        # Timeout for wait_until_formed
        self.deadline = None

        # Callbacks must be called outside of the locks and after the
        # state machine finishes transitioning.
        self.pending_callbacks = []

        self.sm = BondSM_sm(self)
        # self.sm.setDebugFlag(True)
        self.lock = threading.RLock()
        self.condition = threading.Condition(self.lock)

        # Sets the default timeout values
        self.connect_timeout = Constants.DEFAULT_CONNECT_TIMEOUT
        self.heartbeat_timeout = Constants.DEFAULT_HEARTBEAT_TIMEOUT
        self.disconnect_timeout = Constants.DEFAULT_DISCONNECT_TIMEOUT
        self.heartbeat_period = Constants.DEFAULT_HEARTBEAT_PERIOD

        # queue_size 1 : avoid having a client receive backed up, potentially
        # late heartbearts, discussion@https://github.com/ros/bond_core/pull/10
        self.pub = self.node.create_publisher(Status, self.topic, 1)

    def get_connect_timeout(self):
        return self.__connect_timeout

    def set_connect_timeout(self, dur):
        assert not self.__started
        self.__connect_timeout = dur
        self.connect_timer = Timeout(as_ros_duration(dur), self._on_connect_timeout)
    connect_timeout = property(get_connect_timeout, set_connect_timeout)

    def get_heartbeat_timeout(self):
        return self.__heartbeat_timeout

    def set_heartbeat_timeout(self, dur):
        assert not self.__started
        self.__heartbeat_timeout = dur
        self.heartbeat_timer = Timeout(as_ros_duration(dur), self._on_heartbeat_timeout)
    heartbeat_timeout = property(get_heartbeat_timeout, set_heartbeat_timeout)

    def get_disconnect_timeout(self):
        return self.__disconnect_timeout

    def set_disconnect_timeout(self, dur):
        assert not self.__started
        self.__disconnect_timeout = dur
        self.disconnect_timer = Timeout(as_ros_duration(dur), self._on_disconnect_timeout)
    disconnect_timeout = property(get_disconnect_timeout, set_disconnect_timeout)

    def get_heartbeat_period(self):
        return self.__heartbeat_period

    def set_heartbeat_period(self, per):
        assert not self.__started
        self.__heartbeat_period = as_float_duration(per)
    heartbeat_period = property(get_heartbeat_period, set_heartbeat_period)

    # \brief Re-form the bond when a newer sister instance appears.
    #
    # Off by default. When on, a bond that was not broken locally goes back to
    # waiting for its sister when a sister instance with a newer start time shows
    # up (e.g. the sister's process restarted), and calls on_formed again once it
    # connects. A formed bond whose sister is replaced breaks first.
    def set_reform_on_restart(self, reform):
        assert not self.__started
        self.reform_on_restart = reform

    # \brief Starts the bond and connects to the sister process.
    def start(self):
        with self.lock:
            self.connect_timer.reset()
            self.sub = self.node.create_subscription(Status, self.topic, self._on_bond_status, 100)

            self.thread = threading.Thread(target=self._publishing_thread)
            self.thread.daemon = True
            self.thread.start()
            self.__started = True

    def _on_connect_timeout(self):
        with self.lock:
            self.sm.ConnectTimeout()
        self._flush_pending_callbacks()

    def _on_heartbeat_timeout(self):
        # Checks that heartbeat timeouts haven't been disabled globally
        try:
            if not self.node.has_parameter(Constants.DISABLE_HEARTBEAT_TIMEOUT_PARAM):
                self.node.declare_parameter(Constants.DISABLE_HEARTBEAT_TIMEOUT_PARAM, False)
        except ParameterAlreadyDeclaredException:
            pass
        disable_heartbeat_timeout = self.node.get_parameter(
            Constants.DISABLE_HEARTBEAT_TIMEOUT_PARAM).value
        if disable_heartbeat_timeout:
            self.node.get_logger().warn(
                f'Heartbeat timeout is disabled.  \
                Not breaking bond (topic: {self.topic}, id: {self.id})')
            return

        with self.lock:
            self.sm.HeartbeatTimeout()
        self._flush_pending_callbacks()

    def _on_disconnect_timeout(self):
        with self.lock:
            self.sm.DisconnectTimeout()
        self._flush_pending_callbacks()

    def __del__(self):
        self.shutdown()

    def shutdown(self):
        if not self.is_shutdown:
            self.sub.destroy()
            with self.lock:
                self.is_shutdown = True
                if self.sm.getState().getName() != 'SM.Dead':
                    self.break_bond()
                self.pub.destroy()
                self.condition.notify_all()
                self.connect_timer.cancel()
                if self.deadline:
                    self.deadline.cancel()

    def _on_bond_status(self, msg):
        # Filters out messages from other bonds and messages from ourself
        if msg.id != self.id or msg.instance_id == self.instance_id:
            return
        with self.lock:
            if msg.instance_id != self.sister_instance_id:
                # Only an instance newer than the current sister can take its place;
                # anything else is stale, e.g. left over from a restart.
                newer = not self.sister_instance_id or \
                    msg.instance_start_ns > self.sister_start_ns
                # A dying instance is never adopted as a new sister.
                if not newer or not msg.active:
                    self.node.get_logger().debug(
                        f'Ignoring status for bond {self.id} from instance '
                        f'{msg.instance_id}, sister is {self.sister_instance_id}')
                    return

                if self.sm.getState().getName() != 'SM.WaitingForSister':
                    # Bonded (or dead) and a newer instance showed up: the sister restarted.
                    if not self.reform_on_restart or self.broken_locally:
                        self.node.get_logger().debug(
                            f'Ignoring newer instance {msg.instance_id} for bond '
                            f'{self.id}, not re-forming')
                        return
                    self.node.get_logger().info(
                        f'Sister of bond {self.id} restarted '
                        f'(instance {msg.instance_id}), re-forming')
                    if self.sm.getState().getName() != 'SM.Dead':
                        self.sm.SisterDead()
                    self._reform()
                self.sister_instance_id = msg.instance_id
                self.sister_start_ns = msg.instance_start_ns

            if msg.active:
                self.sm.SisterAlive()
            else:
                self.sm.SisterDead()

                # Immediate ack for sister's death notification
                if self.sister_died_first:
                    self._publish(False)
        self._flush_pending_callbacks()

    def _reform(self):
        # Caller holds self.lock. Pending on_broken stays queued ahead of on_formed.
        self.sm.setState(SM.WaitingForSister)
        self.sister_instance_id = None
        self.sister_start_ns = 0
        self.sister_died_first = False
        self.disconnect_timer.cancel()
        self.connect_timer.reset()
        self.condition.notify_all()

    def _publish(self, active):
        msg = Status()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.id = self.id
        msg.instance_id = self.instance_id
        msg.active = active
        msg.heartbeat_timeout = self.heartbeat_timeout
        msg.heartbeat_period = self.heartbeat_period
        msg.instance_start_ns = self.instance_start_ns
        self.pub.publish(msg)

    def _publishing_thread(self):
        with self.lock:
            while not self.is_shutdown:
                state = self.sm.getState().getName()
                if state in ['SM.WaitingForSister', 'SM.Alive']:
                    # Publishing ALIVE
                    self._publish(True)
                    self.condition.wait(self.heartbeat_period)
                elif state == 'SM.AwaitSisterDeath':
                    # Publishing DEAD
                    self._publish(False)
                    self.condition.wait(Constants.DEAD_PUBLISH_PERIOD)
                elif self.reform_on_restart and not self.broken_locally:
                    # Dead, but may re-form if the sister restarts
                    self.condition.wait(self.heartbeat_period)
                else:
                    break

    def _flush_pending_callbacks(self):
        callbacks = []
        with self.lock:
            callbacks = self.pending_callbacks
            self.pending_callbacks = []
        for c in callbacks:
            c()

    # \brief INTERNAL
    def Connected(self):
        self.connect_timer.cancel()
        self.condition.notify_all()
        if self.on_formed:
            self.pending_callbacks.append(self.on_formed)

    # \brief INTERNAL
    def Heartbeat(self):
        self.heartbeat_timer.reset()

    # \brief INTERNAL
    def SisterDied(self):
        self.sister_died_first = True

    # \brief INTERNAL
    def Death(self):
        self.condition.notify_all()
        self.heartbeat_timer.cancel()
        self.disconnect_timer.cancel()
        if self.on_broken:
            self.pending_callbacks.append(self.on_broken)

    # \brief INTERNAL
    def StartDying(self):
        self.heartbeat_timer.cancel()
        self.disconnect_timer.reset()

    # \brief Sets the formed callback
    def set_formed_callback(self, on_formed):
        with self.lock:
            self.on_formed = on_formed

    # \brief Sets the broken callback
    def set_broken_callback(self, on_broken):
        with self.lock:
            self.on_broken = on_broken

    # \brief Blocks until the bond is formed for at most 'duration'.
    #
    # \param timeout Maximum duration to wait.  If None then this call will not timeout.
    # \return true iff the bond has been formed.
    def wait_until_formed(self, timeout=None):
        if self.deadline:
            self.deadline.cancel()
            self.deadline = None
        if timeout:
            self.deadline = Timeout(timeout).reset()
        with self.lock:
            while self.sm.getState().getName() == 'SM.WaitingForSister':
                if not rclpy.ok(context=self.node.context):
                    break
                if self.deadline and self.deadline.left() == Duration(seconds=0):
                    break
                wait_duration = 0.1
                if self.deadline:
                    wait_duration = min(wait_duration, duration_to_sec(self.deadline.left()))
                self.condition.wait(wait_duration)
            return self.sm.getState().getName() != 'SM.WaitingForSister'

    # \brief Blocks until the bond is broken for at most 'duration'.
    #
    # \param timeout Maximum duration to wait.  If None then this call will not timeout.
    # \return true iff the bond has been broken, even if it has never been formed.
    def wait_until_broken(self, timeout=None):
        if self.deadline:
            self.deadline.cancel()
            self.deadline = None
        if timeout:
            self.deadline = Timeout(timeout).reset()
        with self.lock:
            while self.sm.getState().getName() != 'SM.Dead':
                if not rclpy.ok(context=self.node.context):
                    break
                if self.deadline and self.deadline.left() == Duration(seconds=0):
                    break
                wait_duration = 0.1
                if self.deadline:
                    wait_duration = min(wait_duration, duration_to_sec(self.deadline.left()))
                self.condition.wait(wait_duration)
            return self.sm.getState().getName() == 'SM.Dead'

    # \brief Indicates if the bond is broken
    # \return true iff the bond has been broken
    def is_broken(self):
        with self.lock:
            return self.sm.getState().getName() == 'SM.Dead'

    # \brief Breaks the bond, notifying the other process.
    def break_bond(self):
        with self.lock:
            self.broken_locally = True
            self.sm.Die()
            self._publish(False)
        self._flush_pending_callbacks()

    def __repr__(self):
        return '[Bond %s, Instance %s (%s)]' % \
            (self.id, self.instance_id, self.sm.getState().getName())
