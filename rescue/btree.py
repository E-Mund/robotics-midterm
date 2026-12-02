import functools
from enum import Enum

import py_trees
import py_trees_ros
import rclpy
from action_msgs.msg import GoalStatus
from frontier_exploration_ros2.srv import ControlExploration
from geometry_msgs.msg import Point, PointStamped
from nav2_msgs.action import NavigateToPose
from project_status.msg import Status as StatusMsg
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import Empty

DEPTH = 10
RESTART_TICKS = 5  # ticks between stopping a finished explorer and restarting it

# ONGOING is the behaviour's own RUNNING status. FAILED is a goal Nav2 gave up
# on: it stays received but is not sought again until it is re-published.
State = Enum("State", ["PENDING", "FAILED", "COMPLETE"])


@functools.cache
def nav_client(node):
    """The one Nav2 client, shared by every behaviour that sends a goal."""
    return ActionClient(node, NavigateToPose, "navigate_to_pose")


class HumanFound(py_trees.behaviour.Behaviour):
    location = None  # where the human is, once known
    goal = None  # the Nav2 goal for it, until it has been sent

    def setup(self, **kwargs):
        node = kwargs["node"]
        node.create_subscription(
            Point,
            "human_location",
            self.callback,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        node.create_subscription(
            Point,
            "other_human_location",
            self.callback,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.nav = nav_client(node)

    def callback(self, msg):
        if self.location is None:
            self.location = msg
            self.goal = NavigateToPose.Goal()
            self.goal.pose.header.frame_id = "map"
            self.goal.pose.pose.position = msg

    def update(self):
        if self.location is not None:
            # Sent on the second tick: the first one only succeeds, so the
            # selector stops exploration and the goals before Nav2 is used.
            if self.goal and self.status == py_trees.common.Status.SUCCESS:
                self.nav.send_goal_async(self.goal)
                self.goal = None
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.FAILURE


class GoTo(py_trees.behaviour.Behaviour):
    """Drive to the point published on a topic, once. The name is the topic."""

    def __init__(self, name, after=None):
        super().__init__(name)
        self.after = after
        self.msg = None
        self.state = State.PENDING
        self.goal = None  # send future, then goal handle

    def setup(self, **kwargs):
        node = kwargs["node"]
        node.create_subscription(PointStamped, self.name, self.callback, DEPTH)
        self.nav = nav_client(node)

    def callback(self, msg):
        if self.state == State.COMPLETE:
            return print("Goal already completed")
        if self.status == py_trees.common.Status.RUNNING:
            return print("Goal currently ongoing")
        self.msg = msg
        self.state = State.PENDING

    def update(self):
        if self.msg is None or self.state != State.PENDING:
            return py_trees.common.Status.FAILURE
        if self.after and self.after.state != State.COMPLETE:
            return py_trees.common.Status.FAILURE
        if self.status != py_trees.common.Status.RUNNING:
            # First tick: only take over, so the selector stops exploration
            # and lower goals a tick before this goal is sent.
            return py_trees.common.Status.RUNNING
        if self.goal is None:
            self.goal = self.nav.send_goal_async(createGoal(self.msg))
            self.goal.add_done_callback(self.accepted)
        return py_trees.common.Status.RUNNING

    def accepted(self, future):
        handle = future.result()
        if self.goal is not future:  # interrupted before Nav2 answered
            if handle.accepted:
                handle.cancel_goal_async()
        elif handle.accepted:
            print(f"{self.name} - in progress")
            self.goal = handle
            handle.get_result_async().add_done_callback(
                lambda future: self.finished(handle, future)
            )
        else:
            self.state = State.FAILED

    def finished(self, handle, future):
        if future.result().status == GoalStatus.STATUS_SUCCEEDED:
            self.state = State.COMPLETE
        elif self.goal is handle:  # not interrupted, so Nav2 failed
            self.state = State.FAILED

    def terminate(self, new_status):
        if new_status == py_trees.common.Status.INVALID and hasattr(
            self.goal, "cancel_goal_async"
        ):
            self.goal.cancel_goal_async()
        self.goal = None


class Explore(py_trees.behaviour.Behaviour):
    restart = None  # ticks left until a finished explorer is started again

    def setup(self, **kwargs):
        self.client = kwargs["node"].create_client(
            ControlExploration, "/control_exploration")
        while not self.client.wait_for_service(timeout_sec=1.0):
            print("Waiting on exploration client")
        kwargs["node"].create_subscription(
            Empty, "exploration_complete", self.completed, DEPTH)

    def completed(self, msg):
        # The explorer gives up for good once it sees no frontier, even if
        # the other robot was only standing in front of the last one.
        if self.status == py_trees.common.Status.RUNNING and self.restart is None:
            self.send(ControlExploration.Request.ACTION_STOP)
            self.restart = RESTART_TICKS

    def initialise(self):
        self.send(ControlExploration.Request.ACTION_START)

    def update(self):
        if self.restart is not None:
            self.restart -= 1
            if self.restart <= 0:
                self.restart = None
                self.send(ControlExploration.Request.ACTION_START)
        return py_trees.common.Status.RUNNING

    def terminate(self, new_status):
        self.restart = None
        self.send(ControlExploration.Request.ACTION_STOP)

    def send(self, action):
        request = ControlExploration.Request()
        request.action = action
        self.client.call_async(request)


def createGoal(msg: PointStamped) -> NavigateToPose.Goal:
    goal = NavigateToPose.Goal()
    goal.pose.header = msg.header
    goal.pose.pose.position.x = msg.point.x
    goal.pose.pose.position.y = msg.point.y
    goal.pose.pose.orientation.w = 1.0
    return goal


def main():
    rclpy.init()
    human = HumanFound("HumanFound")
    goal1 = GoTo("goal1")
    goal2 = GoTo("goal2", after=goal1)
    goal3 = GoTo("goal3")
    # Priority order: the human, the emergency goal, goal 1, goal 2, exploring.
    root = py_trees.composites.Selector("Root", memory=False, children=[
        human,
        goal3,
        goal1,
        goal2,
        Explore("Explore"),
    ])
    print(py_trees.display.unicode_tree(root))
    tree = py_trees_ros.trees.BehaviourTree(root)
    tree.setup(timeout=15)
    status_pub = tree.node.create_publisher(StatusMsg, "status", DEPTH)

    def publishStatus(tree):
        status = StatusMsg()
        status.goal1_received = goal1.msg is not None
        status.goal1_achieved = goal1.state == State.COMPLETE
        status.goal2_received = goal2.msg is not None
        status.goal2_achieved = goal2.state == State.COMPLETE
        status.emergency = goal3.status == py_trees.common.Status.RUNNING
        status.human_found = human.location is not None
        if human.location is not None:
            status.human_location = human.location
        status_pub.publish(status)

    tree.add_post_tick_handler(publishStatus)
    tree.tick_tock(period_ms=1000)
    rclpy.spin(tree.node)


if __name__ == "__main__":
    main()
