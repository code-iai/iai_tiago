#!/usr/bin/env python3
from time import sleep

import numpy as np
import rclpy
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Joy
from semantic_digital_twin.adapters.ros import background_node
from unique_identifier_msgs.msg import UUID


class JoystickWatchdogEStop:
    cancel_msg = "Canceling active Giskard goals on /giskard/command."

    def __init__(self, client_executor=None, node: Node | None = None):
        self.node = node if node is not None else background_node.get_node()
        self.joystick_active = False
        self.cmd_vel_called = False
        self._prev_joy_triggered = False
        self.client_executor = client_executor

        action_name = str(
            self._declare_or_get_parameter("action_name", "/giskard/command")
        ).rstrip("/")
        joy_topic = str(self._declare_or_get_parameter("joy_topic", "/joy"))
        cmd_vel_topic = str(self._declare_or_get_parameter("cmd_vel_topic", "/joy_vel"))
        self.axis_deadband = float(
            self._declare_or_get_parameter("axis_deadband", 0.05)
        )
        watchdog_period_sec = float(
            self._declare_or_get_parameter("watchdog_period_sec", 1.0)
        )

        self.cancel_service_name = f"{action_name}/_action/cancel_goal"
        self._cancel_client = self.node.create_client(
            CancelGoal, self.cancel_service_name
        )

        self.joy_sub = self.node.create_subscription(Joy, joy_topic, self._joy_cb, 10)
        self.cmd_vel_sub = self.node.create_subscription(
            Twist, cmd_vel_topic, self._cmd_vel_cb, 10
        )
        self.timer = self.node.create_timer(watchdog_period_sec, self._timer_cb)

    def _declare_or_get_parameter(self, name: str, default):
        if self.node.has_parameter(name):
            return self.node.get_parameter(name).value
        return self.node.declare_parameter(name, default).value

    def _cancel_goals(self):
        self.node.get_logger().warn(self.cancel_msg)

        if self.client_executor is not None:
            try:
                future = self.client_executor.cancel_goal_async()
                future.add_done_callback(self._done_cb)
                return
            except Exception as exc:
                self.node.get_logger().error(
                    f"GiskardClientExecutor cancel failed: {exc}"
                )

        if not self._cancel_client.service_is_ready():
            self.node.get_logger().error(
                f"Cancel service not ready on {self.cancel_service_name}."
            )
            return

        # Zero UUID cancels all active/pending goals on the action server
        req = CancelGoal.Request()
        req.goal_info.goal_id = UUID()
        future = self._cancel_client.call_async(req)
        future.add_done_callback(self._done_cb)

    def _done_cb(self, future):
        try:
            future.result()
        except Exception as exc:
            self.node.get_logger().error(f"Goal cancel failed: {exc}")

    def _timer_cb(self):
        if self.cmd_vel_called:
            self.cmd_vel_called = False
        elif self.joystick_active:
            self.node.get_logger().info("joy stick deactivated")
            self.joystick_active = False

    def _cmd_vel_cb(self, msg: Twist):
        if not self.joystick_active:
            self.node.get_logger().warn("joystick got activated")
            self._cancel_goals()
        self.joystick_active = True
        self.cmd_vel_called = True

    def _joy_cb(self, joy_msg: Joy):
        buttons = np.asarray(joy_msg.buttons)
        axes = np.asarray(joy_msg.axes, dtype=float)
        btn_active = bool(buttons.size > 0 and np.any(buttons[:4] != 0))
        axis_active = bool(
            axes.size > 0 and np.any(np.abs(axes[-2:]) > self.axis_deadband)
        )
        triggered = btn_active or axis_active

        if triggered and not self._prev_joy_triggered:
            self._cancel_goals()
        self._prev_joy_triggered = triggered

    def close(self):
        self.node.destroy_timer(self.timer)
        self.node.destroy_subscription(self.joy_sub)
        self.node.destroy_subscription(self.cmd_vel_sub)
        self.node.destroy_client(self._cancel_client)


def main(args=None):
    background_node.init_node("giskard_e_stop")
    watchdog = JoystickWatchdogEStop()
    try:
        while rclpy.ok():
            sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        watchdog.close()
        background_node.shutdown()


if __name__ == "__main__":
    main()
