import math

import py_trees
from geometry_msgs.msg import Point, PointStamped, PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.duration import Duration
from rclpy.time import Time
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Empty
import tf2_geometry_msgs
from tf2_ros import TransformException

from frontier_exploration_ros2.srv import ControlExploration

Status = py_trees.common.Status
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class NavigateTo(py_trees.behaviour.Behaviour):
    def __init__(self, name, goal_key, ns, tf_buffer, radius=1.0, retry_s=1.0):
        super().__init__(name)
        self.goal_key = goal_key
        self.map_frame = f"{ns}/map"
        self.base_frame = f"{ns}/base_footprint"
        self.tf_buffer = tf_buffer
        self.radius = radius
        self.retry_s = retry_s
        self.goal_handle = None
        self.result_future = None
        self.resend_m = 0.3
        self.blackboard = self.attach_blackboard_client(name)
        self.blackboard.register_key(goal_key, access=py_trees.common.Access.READ)

    def setup(self, **kwargs):
        self.node = kwargs["node"]
        self.client = ActionClient(self.node, NavigateToPose, "navigate_to_pose")

    def initialise(self):
        self.target = None
        self.sent_target = None
        self.send_future = None
        self.goal_handle = None
        self.result_future = None
        self.retry_at = None

    def update(self):
        try:
            goal = self.tf_buffer.transform(self.blackboard.get(self.goal_key), self.map_frame)
            self.target = goal.point
        except TransformException as e:
            if self.target is None:
                self.feedback_message = f"no transform: {e}"
                return Status.RUNNING

        distance = self.distance_to_target()
        if distance is None:
            self.feedback_message = "no robot pose"
            return Status.RUNNING
        if distance <= self.radius:
            self.feedback_message = f"within {distance:.2f} m"
            return Status.SUCCESS
        self.feedback_message = f"{distance:.2f} m to go"

        if self.send_future is not None and self.target_moved():
            self.send_future = None
            self.goal_handle = None
            self.result_future = None
            self.retry_at = None

        if self.send_future is None:
            if not self.client.server_is_ready():
                self.feedback_message = "waiting for nav2"
                return Status.RUNNING
            if self.retry_at is not None and self.node.get_clock().now() < self.retry_at:
                return Status.RUNNING
            self.send_future = self.client.send_goal_async(self.make_goal())
            self.sent_target = (self.target.x, self.target.y)
            return Status.RUNNING

        if not self.send_future.done():
            return Status.RUNNING

        if self.goal_handle is None:
            self.goal_handle = self.send_future.result()
            if not self.goal_handle.accepted:
                self.schedule_retry()
                return Status.RUNNING
            self.result_future = self.goal_handle.get_result_async()

        if self.result_future.done():
            self.schedule_retry()
        return Status.RUNNING

    def terminate(self, new_status):
        if self.goal_handle is not None and self.result_future is not None:
            if not self.result_future.done():
                self.goal_handle.cancel_goal_async()

    def schedule_retry(self):
        self.send_future = None
        self.goal_handle = None
        self.result_future = None
        self.retry_at = self.node.get_clock().now() + Duration(seconds=self.retry_s)

    def target_moved(self):
        x, y = self.sent_target
        return math.hypot(self.target.x - x, self.target.y - y) > self.resend_m

    def distance_to_target(self):
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except TransformException:
            return None
        here = tf.transform.translation
        return math.hypot(self.target.x - here.x, self.target.y - here.y)

    def make_goal(self):
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.map_frame
        goal.pose.pose.position.x = self.target.x
        goal.pose.pose.position.y = self.target.y
        goal.pose.pose.orientation.w = 1.0
        return goal


class CheckForVictim(py_trees.behaviour.Behaviour):
    def __init__(self, name, frame):
        super().__init__(name)
        self.frame = frame
        self.victim = None
        self.blackboard = self.attach_blackboard_client(name)
        self.blackboard.register_key("Found_Victim", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key("Victim_Pose", access=py_trees.common.Access.WRITE)

    def setup(self, **kwargs):
        self.node = kwargs["node"]
        self.node.create_subscription(Point, "human_location", self.on_victim, LATCHED)

    def on_victim(self, msg):
        victim = PointStamped()
        victim.header.frame_id = self.frame
        victim.point = msg
        self.victim = victim

    def update(self):
        if self.victim is None:
            self.feedback_message = "looking"
            return Status.SUCCESS
        self.blackboard.set("Found_Victim", True)
        self.blackboard.set("Victim_Pose", self.victim)
        p = self.victim.point
        self.feedback_message = f"victim at ({p.x:.2f}, {p.y:.2f}) in {self.frame}"
        return Status.SUCCESS


class NotifyTeammate(py_trees.behaviour.Behaviour):
    def __init__(self, name, tf_buffer):
        super().__init__(name)
        self.tf_buffer = tf_buffer
        self.sent = None
        self.blackboard = self.attach_blackboard_client(name)
        self.blackboard.register_key("Found_Victim", access=py_trees.common.Access.READ)
        self.blackboard.register_key("Victim_Pose", access=py_trees.common.Access.READ)

    def setup(self, **kwargs):
        self.node = kwargs["node"]
        self.publisher = self.node.create_publisher(PointStamped, "victim", LATCHED)

    def update(self):
        if not self.blackboard.get("Found_Victim"):
            self.feedback_message = "nothing to report"
            return Status.SUCCESS
        pose = self.blackboard.get("Victim_Pose")
        if pose is self.sent:
            return Status.SUCCESS
        try:
            victim = self.tf_buffer.transform(pose, "world")
        except TransformException as e:
            self.feedback_message = f"no transform: {e}"
            return Status.SUCCESS
        self.publisher.publish(victim)
        self.sent = pose
        p = victim.point
        self.feedback_message = f"sent ({p.x:.2f}, {p.y:.2f}) in world"
        return Status.SUCCESS


class ListenForTeammate(py_trees.behaviour.Behaviour):
    def __init__(self, name, teammate):
        super().__init__(name)
        self.topic = f"/{teammate}/victim"
        self.victim = None
        self.blackboard = self.attach_blackboard_client(name)
        self.blackboard.register_key("Teammate_Found_Victim", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key("Teammate_Victim_Pose", access=py_trees.common.Access.WRITE)

    def setup(self, **kwargs):
        self.node = kwargs["node"]
        self.node.create_subscription(PointStamped, self.topic, self.on_victim, LATCHED)

    def on_victim(self, msg):
        self.victim = msg

    def update(self):
        if self.victim is None:
            self.feedback_message = f"listening on {self.topic}"
            return Status.SUCCESS
        self.blackboard.set("Teammate_Found_Victim", True)
        self.blackboard.set("Teammate_Victim_Pose", self.victim)
        p = self.victim.point
        self.feedback_message = f"teammate saw victim at ({p.x:.2f}, {p.y:.2f})"
        return Status.SUCCESS


class Explore(py_trees.behaviour.Behaviour):
    def __init__(self, name):
        super().__init__(name)
        self.start_future = None

    def setup(self, **kwargs):
        self.node = kwargs["node"]
        self.client = self.node.create_client(ControlExploration, "control_exploration")
        self.node.create_subscription(Empty, "exploration_complete", self.on_complete, LATCHED)
        self.complete = False

    def on_complete(self, msg):
        self.complete = True

    def initialise(self):
        self.complete = False
        self.start_future = None

    def update(self):
        if self.start_future is None:
            if not self.client.service_is_ready():
                self.feedback_message = "waiting for explorer"
                return Status.RUNNING
            self.start_future = self.request(ControlExploration.Request.ACTION_START)
            self.feedback_message = "start requested"
            return Status.RUNNING

        if not self.start_future.done():
            return Status.RUNNING

        response = self.start_future.result()
        running = (
            ControlExploration.Request.STATE_RUNNING,
            ControlExploration.Request.STATE_START_SCHEDULED,
        )
        if not response.accepted and response.state not in running:
            self.feedback_message = f"start refused: {response.message}"
            return Status.FAILURE

        if self.complete:
            self.feedback_message = "house fully explored"
            return Status.SUCCESS
        self.feedback_message = "exploring"
        return Status.RUNNING

    def terminate(self, new_status):
        if self.start_future is not None:
            self.request(ControlExploration.Request.ACTION_STOP)
            self.start_future = None

    def request(self, action):
        request = ControlExploration.Request()
        request.action = action
        return self.client.call_async(request)
