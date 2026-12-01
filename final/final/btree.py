import operator

import py_trees
import py_trees_ros
import rclpy
from rclpy.executors import ExternalShutdownException
from tf2_ros import Buffer, TransformListener

from final.behaviours import (
    CheckForVictim,
    Explore,
    ListenForTeammate,
    NavigateTo,
    NotifyTeammate,
)


def create_root(ns, teammate, tf_buffer):
    init = py_trees.composites.Sequence("Init", memory=True, children=[
        py_trees.behaviours.SetBlackboardVariable(
            "Found_Victim := false", "Found_Victim", False, overwrite=True),
        py_trees.behaviours.SetBlackboardVariable(
            "Teammate_Found_Victim := false", "Teammate_Found_Victim", False, overwrite=True),
    ])

    sense = py_trees.composites.Sequence("Sense", memory=False, children=[
        CheckForVictim("Check_For_Victim", f"{ns}/map"),
        ListenForTeammate("Listen_For_Teammate", teammate),
        NotifyTeammate("Notify_Teammate", tf_buffer),
    ])

    i_found_it = py_trees.composites.Sequence("I Found It", memory=True, children=[
        py_trees.behaviours.CheckBlackboardVariableValue(
            "Is_Victim_Found",
            check=py_trees.common.ComparisonExpression("Found_Victim", True, operator.eq)),
        NavigateTo("Go_To_Victim", "Victim_Pose", ns, tf_buffer),
    ])

    teammate_found_it = py_trees.composites.Sequence("Teammate Found It", memory=True, children=[
        py_trees.behaviours.CheckBlackboardVariableValue(
            "Did_Teammate_Find_Victim",
            check=py_trees.common.ComparisonExpression("Teammate_Found_Victim", True, operator.eq)),
        NavigateTo("Go_To_Teammate", "Teammate_Victim_Pose", ns, tf_buffer),
    ])

    search = py_trees.decorators.SuccessIsRunning("Search", child=Explore("Explore"))

    react = py_trees.composites.Selector("React", memory=False,
                                         children=[i_found_it, teammate_found_it, search])

    mission = py_trees.composites.Sequence("Mission", memory=False, children=[sense, react])

    main = py_trees.composites.Sequence("Main", memory=True, children=[init, mission])

    return py_trees.decorators.Timeout("Timeout 5 min", child=main, duration=300.0)


def main():
    rclpy.init()
    node = rclpy.create_node("btree")
    ns = node.get_namespace().strip("/")
    teammate = node.declare_parameter("teammate", "").value

    tf_buffer = Buffer()
    TransformListener(tf_buffer, node)

    tree = py_trees_ros.trees.BehaviourTree(create_root(ns, teammate, tf_buffer))
    tree.setup(node=node, timeout=15)
    start = node.get_clock().now()

    reported = []

    def stop_when_finished(tree):
        status = tree.root.status
        if status not in (py_trees.common.Status.SUCCESS, py_trees.common.Status.FAILURE):
            return
        if not reported:
            elapsed = (node.get_clock().now() - start).nanoseconds / 1e9
            result = "complete" if status == py_trees.common.Status.SUCCESS else "failed"
            node.get_logger().info(f"mission {result} after {elapsed:.1f} s sim time")
            node.get_logger().info(
                "\n" + py_trees.display.unicode_tree(tree.root, show_status=True))
            reported.append(status)
        if status == py_trees.common.Status.FAILURE:
            tree.timer.cancel()

    tree.tick_tock(period_ms=100, post_tick_handler=stop_when_finished)

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        tree.shutdown()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
