#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
RESTORE - Stochastic V1

P3 - Automatic Behavior Tree assembly from POPF temporal plans.

Python 3.8+
BehaviorTree.CPP v4
Without ROS dependencies.
"""

import argparse
import json
import math
import re
import xml.etree.ElementTree as ET

from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional
from xml.sax.saxutils import quoteattr


# ============================================================
# 1. Robot bindings and execution configuration
# ============================================================

TREE_ID = "Mitsubishi_Dismantling"

S2_TREE_ID = "S2_QTable_Pick"

CHECKPOINT = "Restart_Checkpoint"

RESTARTS = "{@s2_restarts_remaining}"

DETECTIONS = "/tmp/detected_objects.yaml"


@dataclass(frozen=True)
class PickBinding:

    robot: str
    pick: str
    place: str
    alternate_tool: str
    alternate_place: str


# Mapping between machine, physical component and initial tool.

PICK_BINDINGS = {

    ("m0", "bus_bar", "tr2"): PickBinding(
        "righty",
        "Pick_Bus_Bar",
        "Place_Bus_Bar",
        "tr1",
        "Place_Bus_Bar_GR"
    )

}


# ============================================================
# RESTORE - Stochastic V1
# Mapping between operation families and physical components
# ============================================================

# An exact operation binding takes priority over the family.

RESTORE_PROFILES = {

    ("m0", "pick_little"): ("bus_bar", "tr2")

}


# ============================================================
# 2. Supported action families
# ============================================================

S2_ACTIONS = (
    "camera_scan",
    "pick_little",
    "place_little"
)


SIMPLE_OPERATION_PREFIXES = (
    "unscrew_nut_",
    "unscrew_phillips_",
    "cut_",
    "unplug_",
)


PICK_PREFIXES = (
    "pick_big_",
    "pick_little_",
    "pick_module_",
)


PLACE_PREFIXES = (
    "place_big_",
    "place_little_",
    "place_module_",
)


RECOVERY_PREFIXES = (
    "recovery_blocking_screw",
    "recovery_blocking_cable",
    "recovery_blocking_connector",
    "recovery_blocking_zip_tie",
)


# RESTORE execution modes

MODES = (
    "nominal",
    "stochastic_recovery"
)


# Generic recognition of Pick operations.
# Examples:
# pick_little_j0_9
# pick_little_j0_25
# pick_little_j3_42

RESTORE_PICK_RE = re.compile(
    r"(pick_little)_(j\d+_\d+)"
)


# ============================================================
# 3. POPF temporal plan line format
# ============================================================

PLAN_LINE_RE = re.compile(
    r"^(\d+(?:\.\d+)?):\s*"
    r"\(([\w-]+)([^)]*)\)\s*"
    r"\[(\d+(?:\.\d+)?)\]\s*(?:;.*)?$"
)


# ============================================================
# 4. Individual plan action
# ============================================================

@dataclass(frozen=True)
class PlanAction:

    time: float
    name: str
    params: List[str]
    duration: float

    @property
    def is_camera(self) -> bool:

        return self.name.startswith("camera_")

    @property
    def is_wait(self) -> bool:

        return self.name.startswith("wait_")

    @property
    def is_tool_load(self) -> bool:

        return self.name.startswith("tool_load_")

    @property
    def is_tool_unload(self) -> bool:

        return self.name.startswith("tool_unload_")

    @property
    def is_simple_operation(self) -> bool:

        return self.name.startswith(
            SIMPLE_OPERATION_PREFIXES
        )

    @property
    def is_pick(self) -> bool:

        return (
            self.name == "pick_little"
            or self.name.startswith(PICK_PREFIXES)
        )

    @property
    def is_place(self) -> bool:

        return (
            self.name == "place_little"
            or self.name.startswith(PLACE_PREFIXES)
        )

    @property
    def is_control(self) -> bool:

        return self.name == "control"

    @property
    def is_recovery(self) -> bool:

        return self.name.startswith(
            RECOVERY_PREFIXES
        )

    @property
    def instance_name(self) -> str:

        """
        Generate unique identifiers for generic operations.
        """

        if (
            self.is_control or self.is_recovery
        ) and len(self.params) >= 2:

            return (
                f"{self.name}_"
                f"{self.params[0]}_"
                f"{self.params[1]}"
            )

        return self.name


# ============================================================
# 5. Logical Behavior Tree action block
#
# A. Initial operation
#    camera -> tool_load -> operation -> tool_unload
#
# B. Inspection
#    control
#
# C. Deterministic recovery
#    recovery -> tool_load -> operation -> tool_unload
#
# D. Original S2 operation
#    camera_scan -> pick_little -> place_little
#
# E. RESTORE nominal operation
#    camera_jX_Y -> pick_little_jX_Y nominal -> place
#
# F. RESTORE stochastic recovery
#    pick_little_jX_Y stochastic_recovery -> place
# ============================================================

@dataclass(frozen=True)
class ActionBlock:

    camera: Optional[PlanAction]

    tool_load: Optional[PlanAction]

    body: List[PlanAction]

    tool_unload: Optional[PlanAction]

    # RESTORE - Optional execution mode.
    # Previous action blocks remain compatible.

    mode: Optional[str] = None

    @property
    def pick_action(self) -> Optional[PlanAction]:

        return next(
            (a for a in self.body if a.is_pick),
            None
        )

    @property
    def place_action(self) -> Optional[PlanAction]:

        return next(
            (
                a for a in reversed(self.body)
                if a.is_place
            ),
            None
        )

    @property
    def is_pick_place(self) -> bool:

        return (
            self.pick_action is not None
            and self.place_action is not None
        )

    @property
    def is_s2(self) -> bool:

        return (
            self.tool_load is None
            and self.is_pick_place
        )

    @property
    def is_control(self) -> bool:

        return any(
            a.is_control for a in self.body
        )

    @property
    def is_recovery(self) -> bool:

        return any(
            a.is_recovery for a in self.body
        )

    @property
    def is_simple_operation(self) -> bool:

        return any(
            a.is_simple_operation for a in self.body
        )

    @property
    def operation(self) -> PlanAction:

        if self.is_pick_place:

            return self.place_action

        return next(
            a for a in self.body
            if a.is_simple_operation
        )


# ============================================================
# 6. Read the POPF temporal plan
# ============================================================

def parse_plan(plan_path: Path) -> List[PlanAction]:

    actions = []

    with Path(plan_path).open(
        encoding="utf-8-sig"
    ) as file:

        for number, raw in enumerate(file, 1):

            line = raw.strip()

            # POPF may return several successive solutions.
            # Keep the last solution.

            if re.search(
                r";+\s*solution found\s*;*$",
                line,
                re.IGNORECASE
            ):

                actions.clear()
                continue

            # Ignore empty lines and comments.

            if not line or line.startswith(";"):

                continue

            match = PLAN_LINE_RE.fullmatch(line)

            if not match:

                if re.match(
                    r"^[+-]?[\d.]+\s*:|^\(",
                    line
                ):

                    raise ValueError(
                        f"Invalid POPF line {number}: {line}"
                    )

                continue

            start, name, params, duration = match.groups()

            start = float(start)

            duration = float(duration)

            params = params.lower().split()

            if not math.isfinite(start + duration):

                raise ValueError(
                    f"Invalid time at line {number}"
                )

            if any(
                not re.fullmatch(r"[\w-]+", p)
                for p in params
            ):

                raise ValueError(
                    f"Invalid POPF arguments at line {number}"
                )

            name = name.lower().replace("-", "_")

            actions.append(
                PlanAction(
                    time=start,
                    name=name,
                    params=params,
                    duration=duration
                )
            )

    if not actions:

        raise ValueError(
            "No POPF actions found."
        )

    return sorted(
        actions,
        key=lambda a: (a.time, a.name)
    )


# ============================================================
# 7. Transform the plan into logical blocks
# ============================================================

def check_s2_timing(actions):

    if any(a.duration <= 0 for a in actions):

        raise ValueError(
            "S2 durations must be positive."
        )

    for current, following in zip(
        actions,
        actions[1:]
    ):

        if (
            current.time + current.duration
            > following.time + 1e-8
        ):

            raise ValueError(
                f"Overlapping operations: "
                f"{current.name} and {following.name}"
            )


# ------------------------------------------------------------
# 7.1. Original S2 plan
# ------------------------------------------------------------

def group_s2(actions: List[PlanAction]) -> ActionBlock:

    if tuple(a.name for a in actions) != S2_ACTIONS:

        raise ValueError(
            "Expected camera_scan, pick_little, place_little."
        )

    camera, pick, place = actions

    if (
        tuple(pick.params) not in PICK_BINDINGS
        or camera.params != pick.params[:2]
        or place.params != camera.params
    ):

        raise ValueError(
            "Invalid S2 binding."
        )

    check_s2_timing(actions)

    return ActionBlock(
        camera=camera,
        tool_load=None,
        body=[pick, place],
        tool_unload=None
    )


# ------------------------------------------------------------
# 7.2. RESTORE physical component identification
# ------------------------------------------------------------

def binding_key(pick: PlanAction):

    # Original S2 format.

    if pick.name == "pick_little":

        return tuple(pick.params)

    # RESTORE format.

    machine = pick.params[0]

    match = RESTORE_PICK_RE.fullmatch(
        pick.name
    )

    if match is None:

        raise ValueError(
            f"Unsupported Pick operation: {pick.name}"
        )

    family = match.group(1)

    # First look for an operation-specific profile.
    # Otherwise use the operation family.

    profile = RESTORE_PROFILES.get(
        (machine, pick.name),
        RESTORE_PROFILES.get(
            (machine, family)
        )
    )

    if (
        not profile
        or (machine, *profile) not in PICK_BINDINGS
    ):

        raise ValueError(
            f"Unknown binding for {machine}, {pick.name}"
        )

    return (machine, *profile)


# ------------------------------------------------------------
# 7.3. RESTORE - Stochastic V1 blocks
# ------------------------------------------------------------

def group_restore_blocks(
    actions: List[PlanAction]
) -> List[ActionBlock]:

    check_s2_timing(actions)

    blocks = []

    i = 0

    while i < len(actions):

        camera = None

        # Camera acquisition

        if actions[i].is_camera:

            camera = actions[i]
            i += 1

        if i + 1 >= len(actions):

            raise ValueError(
                "Incomplete Pick/Place pair."
            )

        pick = actions[i]

        place = actions[i + 1]

        match = RESTORE_PICK_RE.fullmatch(
            pick.name
        )

        if (
            not match
            or len(pick.params) != 2
            or pick.params[1] not in MODES
        ):

            raise ValueError(
                f"Invalid Pick: "
                f"{pick.name} {pick.params}"
            )

        machine, mode = pick.params

        # Validate robot and component binding.

        binding_key(pick)

        # Preserve the original operation identifier.

        job_id = match.group(2)

        expected_place = f"place_little_{job_id}"

        if (
            place.name != expected_place
            or place.params != [machine]
        ):

            raise ValueError(
                f"Place does not match "
                f"{pick.name} on {machine}."
            )

        # Nominal execution requires a camera acquisition.

        if mode == "nominal":

            if (
                not camera
                or camera.params != [machine, camera.name]
                or not re.fullmatch(
                    r"camera_j\d+_\d+_"
                    + re.escape(machine)
                    + r"_t\d+",
                    camera.name
                )
            ):

                raise ValueError(
                    f"Missing or invalid camera "
                    f"before {pick.name}."
                )

        # Recovery execution reuses the failed target.

        elif camera or blocks:

            raise ValueError(
                "Recovery must start the plan "
                "without a new scan."
            )

        blocks.append(
            ActionBlock(
                camera=camera,
                tool_load=None,
                body=[pick, place],
                tool_unload=None,
                mode=mode
            )
        )

        i += 2

    return blocks


# ------------------------------------------------------------
# 7.4. General action block grouping
# ------------------------------------------------------------

def group_blocks(
    actions: List[PlanAction]
) -> List[ActionBlock]:

    # Original S2 format

    if any(
        a.name in S2_ACTIONS
        for a in actions
    ):

        return [group_s2(actions)]

    # RESTORE - Stochastic V1 format

    has_load = any(
        a.is_tool_load for a in actions
    )

    if any(

        RESTORE_PICK_RE.fullmatch(a.name)

        and len(a.params) == 2

        and (
            a.params[1] in MODES
            or not has_load
        )

        for a in actions

    ):

        return group_restore_blocks(actions)

    # Previous P3 grouping mechanism

    blocks = []

    camera = None

    recovery = None

    stream = iter(actions)

    for action in stream:

        # Camera acquisition

        if action.is_camera:

            camera = action

        # Standalone inspection

        elif action.is_control:

            blocks.append(
                ActionBlock(
                    camera=None,
                    tool_load=None,
                    body=[action],
                    tool_unload=None
                )
            )

        # Deterministic recovery

        elif action.is_recovery:

            recovery = action

        # Tool loading block

        elif action.is_tool_load:

            body = [recovery] if recovery else []

            recovery = None

            for candidate in stream:

                if candidate.is_tool_unload:

                    blocks.append(
                        ActionBlock(
                            camera=camera,
                            tool_load=action,
                            body=body,
                            tool_unload=candidate
                        )
                    )

                    camera = None

                    break

                if candidate.is_camera:

                    camera = candidate

                elif not candidate.is_wait:

                    body.append(candidate)

            else:

                raise ValueError(
                    f"Missing tool_unload after "
                    f"{action.name}"
                )

    if recovery or not blocks:

        raise ValueError(
            "Incomplete plan or unsupported operation."
        )

    return blocks


# ============================================================
# 8. XML helper functions
# ============================================================

def indent(level: int) -> str:

    return "  " * level


def xml_script(
    name: str,
    level: int,
    condition: bool = False
) -> List[str]:

    tag = (
        "ScriptCondition"
        if condition
        else "Script"
    )

    return [
        f'{indent(level)}'
        f'<{tag} name="{name}" code="{name}"/>'
    ]


def xml_updatekb_action(
    action_name: str,
    level: int
) -> List[str]:

    pad = indent(level)

    return [

        pad + "<UpdateKB>",

        *xml_script(action_name, level + 1),

        pad + "</UpdateKB>"

    ]


def object_id_from_pick_or_place(
    action_name: str
) -> str:

    for prefix in PICK_PREFIXES + PLACE_PREFIXES:

        if action_name.startswith(prefix):

            return action_name[len(prefix):]

    return action_name


def wrap_block(name, level, body):

    pad = indent(level)

    return [

        f'{pad}<Fallback name="{name}">',

        *xml_script(
            name + "_done",
            level + 1,
            True
        ),

        f'{pad}  <Sequence name="do_{name}">',

        *body,

        pad + "  </Sequence>",

        pad + "</Fallback>"

    ]


def tool_start(block, level):

    lines = []

    for action in (
        block.camera,
        block.tool_load
    ):

        if action:

            lines += xml_updatekb_action(
                action.name,
                level + 2
            )

    return lines


# ============================================================
# 9. Standalone inspection template
# ============================================================

def emit_control_block(
    block: ActionBlock,
    level: int
) -> List[str]:

    name = next(
        a.instance_name
        for a in block.body
        if a.is_control
    )

    return wrap_block(
        name,
        level,
        xml_updatekb_action(name, level + 2)
    )


# ============================================================
# 10. Simple operation template
# ============================================================

def emit_simple_block(
    block: ActionBlock,
    level: int
) -> List[str]:

    name = block.operation.name

    body = tool_start(block, level)

    body += xml_updatekb_action(
        name,
        level + 2
    )

    body += xml_updatekb_action(
        block.tool_unload.name,
        level + 2
    )

    return wrap_block(
        name,
        level,
        body
    )


# ============================================================
# 11. Monitored Pick/Place template
# ============================================================

def emit_pick_place_block(
    block: ActionBlock,
    level: int
) -> List[str]:

    pick = block.pick_action.name

    place = block.place_action.name

    object_id = object_id_from_pick_or_place(
        place
    )

    held = f"object_held_{object_id}"

    pad = indent(level + 2)

    body = tool_start(block, level)

    body += [

        f'{pad}<ReactiveSequence '
        f'name="{place}_monitored">',

        f'{pad}  <Fallback '
        f'name="verify_{pick}">',

        *xml_script(
            held,
            level + 4,
            True
        ),

        *xml_updatekb_action(
            pick,
            level + 4
        ),

        pad + "  </Fallback>",

        *xml_updatekb_action(
            place,
            level + 3
        ),

        pad + "</ReactiveSequence>"

    ]

    body += xml_updatekb_action(
        block.tool_unload.name,
        level + 2
    )

    return wrap_block(
        place,
        level,
        body
    )


# ============================================================
# 12. Deterministic recovery template
# ============================================================

def emit_recovery_block(
    block: ActionBlock,
    level: int
) -> List[str]:

    name = next(
        a.instance_name
        for a in block.body
        if a.is_recovery
    )

    body = xml_updatekb_action(
        name,
        level + 2
    )

    body += tool_start(block, level)

    for action in block.body:

        if not action.is_recovery:

            body += xml_updatekb_action(
                action.name,
                level + 2
            )

    body += xml_updatekb_action(
        block.tool_unload.name,
        level + 2
    )

    return wrap_block(
        name,
        level,
        body
    )


# ============================================================
# 13. S2 automatic Behavior Tree assembly
# ============================================================

node = ET.SubElement


# ------------------------------------------------------------
# 13.1. QueryAction generation
# ------------------------------------------------------------

def add_query(
    parent,
    binding,
    part,
    failure,
    step
):

    context = json.dumps(

        {
            "domains": ["Pick"],
            "operation": binding.pick,
            "code": failure,
            "recovery_step": step,
        },

        separators=(",", ":")
    )

    return node(
        parent,
        "QueryAction",

        name=f"{part.title()}_Recovery_R{step}",

        selector="QTable",

        restart_checkpoint=CHECKPOINT,

        remaining_restarts=RESTARTS,

        context=f"json({context})"
    )


# ------------------------------------------------------------
# 13.2. UpdateKBDecorator generation
# ------------------------------------------------------------

def add_kb_update(
    parent,
    action,
    robot,
    success=None,
    **attrs
):

    # Preserve the previous event names for original S2 plans.
    # Preserve exact PDDL identifiers for RESTORE operations.

    if action.name in S2_ACTIONS:

        operation = action.name.title()

    else:

        operation = action.name

    machine = action.params[0]

    return node(
        parent,
        "UpdateKBDecorator",

        predicate_on_success=(
            success
            or f"{operation}_done {machine}"
        ),

        predicate_on_failure=(
            f"{operation}_failed {machine}"
        ),

        robot=robot,

        **attrs
    )


# ------------------------------------------------------------
# 13.3. Place operation
# ------------------------------------------------------------

def add_s2_place(
    parent,
    place,
    binding,
    tool_key,
    initial_tool
):

    update = add_kb_update(
        parent,
        place,
        binding.robot
    )

    # Select the placement routine according to the
    # currently mounted tool.

    switch = node(
        update,
        "Switch2",

        variable="{" + tool_key + "}",

        case_1=initial_tool,

        case_2=binding.alternate_tool
    )

    for routine in (
        binding.place,
        binding.alternate_place
    ):

        node(
            switch,
            "PlaceLittleAction",

            robot=binding.robot,

            routine=routine
        )

    node(
        switch,
        "AlwaysFailure"
    )


# ------------------------------------------------------------
# 13.4. Original S2 Pick template
# ------------------------------------------------------------

def add_s2_pick(
    parent,
    pick,
    binding,
    max_attempts
):

    fallback = node(
        parent,
        "Fallback",

        name="Nominal pick or Query recovery"
    )

    update = add_kb_update(
        fallback,
        pick,
        binding.robot
    )

    node(
        update,
        "PickLittleAction",

        robot=binding.robot,

        target="{current}",

        routine=binding.pick
    )

    for step in range(1, max_attempts + 1):

        add_query(
            fallback,
            binding,
            pick.params[1],
            update.get("predicate_on_failure"),
            step
        )


# ------------------------------------------------------------
# 13.5. RESTORE - Automatic stochastic recovery generation
# ------------------------------------------------------------

def add_restore_pick(
    task,
    block,
    binding,
    part,
    attempts
):

    pick = block.pick_action

    robot = binding.robot

    # ========================================================
    # CASE 1 - Nominal execution
    # ========================================================

    if block.mode == "nominal":

        update_pick = add_kb_update(
            task,
            pick,
            robot
        )

        node(
            update_pick,
            "PickLittleAction",

            name=pick.name,

            robot=robot,

            target="{current}",

            routine=binding.pick
        )

        return

    # ========================================================
    # CASE 2 - Stochastic recovery execution
    # ========================================================

    if block.mode != "stochastic_recovery":

        raise ValueError(
            f"Unsupported execution mode: {block.mode}"
        )

    # Initialize recovery variables for the current
    # detected object.

    node(
        task,
        "Script",

        code=(
            "s2_nominal := false; "
            "s2_r1 := false; "
            "s2_r2 := false; "
            "nominal_operation_recovered := false; "
            "@restart_request := ''"
        )
    )

    # Restart the decision for the same detected object.
    # Placement remains outside the restart checkpoint.

    restart = node(
        task,
        "RestartOnRequest",

        checkpoint=CHECKPOINT,

        max_restarts="1",

        remaining_restarts=RESTARTS
    )

    # Main Pick Fallback

    fallback = node(
        restart,
        "Fallback",

        name=pick.name + "_or_recovery"
    )

    # --------------------------------------------------------
    # Branch 1 - Nominal Pick
    # --------------------------------------------------------

    update_pick = add_kb_update(
        fallback,
        pick,
        robot
    )

    # A recovery plan starts with Query.
    # A rollback can subsequently request a nominal retry.

    if block.mode == "stochastic_recovery":

        update_pick.set(
            "_failureIf",
            "@s2_restarts_remaining > 0"
        )

    node(
        update_pick,
        "PickLittleAction",

        name=pick.name,

        robot=robot,

        target="{current}",

        routine=binding.pick,

        _onSuccess="s2_nominal = true"
    )

    # --------------------------------------------------------
    # Branches 2 and 3 - Stochastic QueryAction nodes
    # --------------------------------------------------------

    for step in range(1, attempts + 1):

        query = add_query(
            fallback,
            binding,
            part,
            "Pick_Little_failed " + pick.params[0],
            step
        )

        # Do not execute an already consumed recovery step
        # after a rollback restart.

        query.set(
            "_failureIf",
            f"s2_r{step} || @restart_request != ''"
        )

        query.set(
            "_post",
            f"s2_r{step} = true"
        )

        query.set(
            "_onFailure",
            "nominal_operation_recovered = false"
        )

    # --------------------------------------------------------
    # Record successful recovery
    # --------------------------------------------------------

    recovered = add_kb_update(
        task,
        pick,
        robot,

        success=(
            f"recovery_{part}_done {pick.name}"
        ),

        _skipIf="!s2_r1"
    )

    node(
        recovered,
        "ScriptCondition",

        code=(
            "(s2_nominal || nominal_operation_recovered) "
            "&& @restart_request == ''"
        )
    )

    # --------------------------------------------------------
    # Validate the recovered operation
    # --------------------------------------------------------

    done = add_kb_update(
        task,
        pick,
        robot,

        _skipIf="s2_nominal"
    )

    node(
        done,
        "ScriptCondition",

        code=(
            "nominal_operation_recovered == true "
            "&& @restart_request == ''"
        )
    )


# ------------------------------------------------------------
# 13.6. XML formatting
# ------------------------------------------------------------

def render_tree(root):

    lines = [
        '<?xml version="1.0" encoding="UTF-8"?>'
    ]

    def emit(element, depth):

        pad = "    " * depth

        attrs = "".join(
            f" {key}={quoteattr(value)}"
            for key, value in element.attrib.items()
        )

        if not len(element):

            lines.append(
                f"{pad}<{element.tag}{attrs}/>"
            )

            return

        lines.append(
            f"{pad}<{element.tag}{attrs}>"
        )

        for child in element:

            emit(
                child,
                depth + 1
            )

        lines.append(
            f"{pad}</{element.tag}>"
        )

    emit(root, 0)

    return "\n".join(lines) + "\n"


# ------------------------------------------------------------
# 13.7. Complete S2 Behavior Tree assembly
# ------------------------------------------------------------

def generate_s2_xml(
    block,
    max_attempts
):

    if isinstance(block, ActionBlock):

        blocks = [block]

    else:

        blocks = block

    # ========================================================
    # RESTORE - Stochastic V1
    # Automatic generation of the Phase 3 experimental BT
    # ========================================================

    phase3 = (
        len(blocks) == 1
        and blocks[0].mode == "stochastic_recovery"
    )

    if phase3:

        from dataclasses import replace

        source = blocks[0]

        machine, part, tool = binding_key(
            source.pick_action
        )

        # Adapt the PDDL actions to the original S2 template.

        pick = replace(
            source.pick_action,

            name="pick_little",

            params=[
                machine,
                part,
                tool
            ]
        )

        place = replace(
            source.place_action,

            name="place_little",

            params=[
                machine,
                part
            ]
        )

        # Preserve the original POPF block.
        # Use a local copy for the experimental BT template.

        blocks = [
            replace(
                source,
                body=[pick, place],
                mode=None
            )
        ]

    first = blocks[0]

    legacy = first.mode is None

    resume = (
        first.mode == "stochastic_recovery"
    )

    # Behavior Tree identification

    if legacy:

        tree_id = S2_TREE_ID

    elif resume:

        tree_id = "RESTORE_S2_Resume"

    else:

        tree_id = "RESTORE_S2_QTable"

    # XML root

    root = ET.Element(
        "root",

        BTCPP_format="4",

        main_tree_to_execute=tree_id
    )

    tree = node(
        root,
        "BehaviorTree",

        ID=tree_id
    )

    sequence = node(
        tree,
        "Sequence"
    )

    # Retrieve robot configuration

    key = binding_key(
        first.pick_action
    )

    robot = PICK_BINDINGS[key].robot

    tool_key = robot + "_loaded_tool"

    # --------------------------------------------------------
    # Robot connection and initial tool configuration
    # --------------------------------------------------------

    if not resume:

        node(
            sequence,
            "RobotConnectAction",

            robot=robot,

            module="Zivid_position",

            task="T_ROB1"
        )

        node(
            sequence,
            "SetBlackboard",

            output_key=tool_key,

            value=key[2]
        )

    # --------------------------------------------------------
    # Assemble operation blocks in their planned order
    # --------------------------------------------------------

    for current_block in blocks:

        key = binding_key(
            current_block.pick_action
        )

        _, part, tool = key

        binding = PICK_BINDINGS[key]

        if binding.robot != robot:

            raise ValueError(
                "Different robots in one S2 sequence."
            )

        cycle = sequence

        # Preserve the initial S2 template.

        if legacy:

            restart = node(
                sequence,
                "RestartOnRequest",

                checkpoint=CHECKPOINT,

                max_restarts="1",

                remaining_restarts=RESTARTS
            )

            cycle = node(
                restart,
                "Sequence",

                name=(
                    "Scan, pick and place "
                    + part.replace("_", " ")
                )
            )

        # ----------------------------------------------------
        # Camera acquisition
        # ----------------------------------------------------

        if current_block.camera or phase3:

            if legacy:

                parent = cycle

            else:

                parent = add_kb_update(
                    cycle,
                    current_block.camera,
                    robot
                )

            node(
                parent,
                "CameraAction",

                code="",

                routine="camera_scan",

                detected_objects=DETECTIONS
            )

            # Load detected objects into the blackboard.

            label = part.replace("_", " ").title()

            node(
                cycle,
                "LoadDetectedObjectsAction",

                name=f"Load {label} Detections",

                path=DETECTIONS
            )

            if not legacy:

                node(
                    cycle,
                    "Script",

                    code="s2_processed := false"
                )

            # Iterate over detected objects.

            objects = node(
                cycle,
                "ForeachDetectedObjectDecorator",

                list=(
                    "{detected_objects."
                    + part
                    + "}"
                ),

                current="{current}"
            )

            task = node(
                objects,
                "Sequence"
            )

        # ----------------------------------------------------
        # Recovery-only plan
        # ----------------------------------------------------

        else:

            # Reuse the active execution blackboard.

            for entry in (
                robot,
                "current",
                tool_key
            ):

                node(
                    sequence,
                    "WasEntryUpdated",

                    entry=entry
                )

            task = sequence

        # ----------------------------------------------------
        # Pick and stochastic recovery
        # ----------------------------------------------------

        if legacy:

            add_s2_pick(
                task,
                current_block.pick_action,
                binding,
                max_attempts
            )

        else:

            # Check the initial tool configuration.

            node(
                task,
                "ScriptCondition",

                code=f"{tool_key} == '{tool}'"
            )

            add_restore_pick(
                task,
                current_block,
                binding,
                part,
                max_attempts
            )

        # ----------------------------------------------------
        # Common Place operation
        # ----------------------------------------------------

        add_s2_place(
            task,
            current_block.place_action,
            binding,
            tool_key,
            tool
        )

        # Reject an empty detection list.

        if not legacy and current_block.camera:

            node(
                task,
                "Script",

                code="s2_processed = true"
            )

            node(
                cycle,
                "ScriptCondition",

                code="s2_processed == true"
            )

    return render_tree(root)


# ============================================================
# 14. Complete XML generation
# ============================================================

def generate_xml(
    blocks: List[ActionBlock],
    max_attempts: int = 2
) -> str:

    if not blocks:

        raise ValueError(
            "Cannot generate an empty Behavior Tree."
        )

    if max_attempts not in (1, 2):

        raise ValueError(
            "Invalid recovery attempt count."
        )

    # --------------------------------------------------------
    # Original S2 and RESTORE plans
    # --------------------------------------------------------

    if any(b.is_s2 for b in blocks):

        if not all(b.is_s2 for b in blocks):

            raise ValueError(
                "Mixed S2 and tool blocks are not supported."
            )

        return generate_s2_xml(
            blocks,
            max_attempts
        )

    # --------------------------------------------------------
    # Previous P3 XML generation
    # --------------------------------------------------------

    lines = [

        '<?xml version="1.0" encoding="UTF-8"?>',

        f'<root BTCPP_format="4" '
        f'main_tree_to_execute="{TREE_ID}">',

        f'  <BehaviorTree ID="{TREE_ID}">',

        '    <Sequence name="Sequence_Generated_plan">',

    ]

    for block in blocks:

        if block.is_control:

            lines += emit_control_block(
                block,
                3
            )

        elif block.is_recovery:

            lines += emit_recovery_block(
                block,
                3
            )

        elif block.is_pick_place:

            lines += emit_pick_place_block(
                block,
                3
            )

        elif block.is_simple_operation:

            lines += emit_simple_block(
                block,
                3
            )

        else:

            raise ValueError(
                f"Unsupported block: {block.body}"
            )

    lines += [

        "    </Sequence>",

        "  </BehaviorTree>",

        "",

        "  <TreeNodesModel>",

        '    <Decorator ID="UpdateKB" editable="true"/>',

        "  </TreeNodesModel>",

        "",

        "</root>",

        "",

    ]

    return "\n".join(lines)


# ============================================================
# 15. Main program
# ============================================================

def main() -> None:

    parser = argparse.ArgumentParser(

        description=(
            "RESTORE - Stochastic V1 - "
            "Automatic Behavior Tree generation from POPF plans"
        )
    )

    parser.add_argument(
        "plan",

        type=Path,

        nargs="?",

        default=Path("plan.txt"),

        help="Input POPF temporal plan"
    )

    parser.add_argument(
        "-o",
        "--output",

        type=Path,

        help="Output Behavior Tree XML file"
    )

    parser.add_argument(
        "--max-attempts",

        type=int,

        choices=(1, 2),

        help="Maximum number of stochastic recovery attempts"
    )

    args = parser.parse_args()

    try:

        # Read the temporal plan.

        actions = parse_plan(args.plan)

        # Group operations into logical blocks.

        blocks = group_blocks(actions)

        if (
            args.max_attempts
            and not blocks[0].is_s2
        ):

            raise ValueError(
                "--max-attempts requires an S2 plan."
            )

        # Generate the Behavior Tree.

        xml = generate_xml(
            blocks,
            args.max_attempts or 2
        )

        # Validate the XML structure.

        root = ET.fromstring(xml)

        tree_id = root.get(
            "main_tree_to_execute"
        )

        # Generate the XML next to the input plan.

        output = (
            args.output
            or args.plan.with_name(
                tree_id + ".xml"
            )
        )

        if output.resolve() == args.plan.resolve():

            raise ValueError(
                "Input and output files must be different."
            )

        if output.suffix.lower() != ".xml":

            raise ValueError(
                "The output file must have an XML extension."
            )

        output.parent.mkdir(
            parents=True,
            exist_ok=True
        )

        output.write_text(
            xml,
            encoding="utf-8"
        )

        # Generation report

        query_count = len(
            root.findall(".//QueryAction")
        )

        print()
        print("===== RESTORE P3 =====")
        print(f"Tree ID       : {tree_id}")
        print(f"Plan actions  : {len(actions)}")
        print(f"Action blocks : {len(blocks)}")
        print(f"Query actions : {query_count}")
        print(f"Generated XML : {output.resolve()}")

    except (
        OSError,
        ValueError,
        RuntimeError,
        ET.ParseError
    ) as error:

        parser.error(str(error))


if __name__ == "__main__":
    main()