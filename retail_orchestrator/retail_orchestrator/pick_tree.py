"""Behaviour tree for one item of an order (py_trees).

    item <name>                      Sequence
    |-- known item?                  Condition
    `-- pick or recover              Selector
        |-- pick and place           Sequence
        |   |-- locate               (camera detection, else nominal position)
        |   |-- open gripper
        |   |-- pre-grasp            Retry x attempts
        |   |-- approach             Retry x attempts (backs out between tries)
        |   |-- grasp                (close, check finger positions, attach)
        |   |-- retreat              Retry x attempts
        |   |-- lift                 Retry x attempts
        |   |-- move to bin          Retry x attempts
        |   |-- release
        |   `-- home                 Retry x attempts
        `-- recover and fail         Sequence
            |-- recover              (open, detach, back out, home)
            `-- report failure       Failure

Robot actions block (MoveIt, gripper), so each runs in its own thread: the leaf is
RUNNING while the action executes and SUCCESS or FAILURE when it returns. The tree
is ticked at 10 Hz by order_manager.
"""
import threading

import py_trees
from py_trees.common import Status


class Action(py_trees.behaviour.Behaviour):
    """Leaf that runs one blocking robot action in a worker thread."""

    def __init__(self, name, fn, announce=None):
        super().__init__(name)
        self._fn = fn
        self._announce = announce
        self._result = None

    def initialise(self):
        self._result = None
        if self._announce:
            self._announce(self.name)
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        try:
            self._result = bool(self._fn())
        except Exception as exc:  # a failed action must not kill the tree
            self.logger.error(f"{self.name}: {exc}")
            self._result = False

    def update(self):
        if self._result is None:
            return Status.RUNNING
        return Status.SUCCESS if self._result else Status.FAILURE


class Condition(py_trees.behaviour.Behaviour):
    """Leaf that checks a condition immediately."""

    def __init__(self, name, fn):
        super().__init__(name)
        self._fn = fn

    def update(self):
        return Status.SUCCESS if self._fn() else Status.FAILURE


def build_item_tree(om, order_id, name, known_items, attempts):
    """Tree that picks `name` from the shelf and places it in the bin, or recovers."""
    plan = {}
    state = {"step": None}

    def say(label):
        state["step"] = label
        om._say(f"{order_id}/{name}: {label}")

    def recover():
        om._say(f"{order_id}/{name}: failed at '{state['step']}', recovering")
        om._recover()
        return True

    def act(label, fn):
        return Action(label, fn, announce=say)

    def retry(label, fn):
        return py_trees.decorators.Retry(name=f"retry {label}", child=act(label, fn),
                                         num_failures=attempts)

    def locate():
        plan.update(om.plan_item(name))
        return True

    pick = py_trees.composites.Sequence(name="pick and place", memory=True, children=[
        act("locate", locate),
        act("open gripper", lambda: om._gripper("open", name)),
        retry("pre-grasp", lambda: om._move_pose(*plan["pre"], "pre-grasp", attempts=1)),
        retry("approach", lambda: om._move_line(*plan["grasp"], "approach", attempts=1,
                                                 backout=plan["pre"])),
        act("grasp", lambda: om._gripper("close", name)),
        retry("retreat", lambda: om._move_line(*plan["out"], "retreat", min_fraction=0.6, attempts=1)),
        retry("lift", lambda: om._move_line(*plan["lift"], "lift", min_fraction=0.5, attempts=1)),
        retry("move to bin", lambda: om._move_pose(*plan["drop"], "drop zone", plan["drop_quat"],
                                                    plan["carry_speed"], attempts=1)),
        act("release", lambda: om._gripper("open", name)),
        retry("home", lambda: om._move_joints(plan["home"], "home", attempts=1)),
    ])
    recover = py_trees.composites.Sequence(name="recover and fail", memory=True, children=[
        Action("recover", recover),
        py_trees.behaviours.Failure(name="report failure"),
    ])
    pick_or_recover = py_trees.composites.Selector(name="pick or recover", memory=True,
                                                   children=[pick, recover])
    return py_trees.composites.Sequence(name=f"item {name}", memory=True, children=[
        Condition("known item?", lambda: name in known_items),
        pick_or_recover,
    ])
