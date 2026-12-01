# Copyright 2026 The RPent Authors.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Task definitions for the single-Franka RPent extension."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class FrankaTask:
    """One real-robot task presented to the planner."""

    name: str
    instruction: str
    success_criteria: str
    constraints: tuple[str, ...]
    setup: str = ""
    vla_instruction: str | None = None


FRANKA_TASKS = {
    0: FrankaTask(
        name="primitive_smoke_test",
        instruction=(
            "Inspect the current state, then exercise one conservative translation, "
            "one conservative rotation, and the gripper controls."
        ),
        success_criteria=(
            "Every requested primitive returns a usable result and the synchronized "
            "camera/state snapshots agree with the commanded change."
        ),
        constraints=(
            "Keep translation commands at or below 0.02 m per call.",
            "Keep rotation commands at or below 0.15 rad per call.",
            "Stop immediately if images or state indicate unsafe motion.",
        ),
    ),
    1: FrankaTask(
        name="vla_grasp",
        instruction=(
            "Use bounded analytic motion to stage near the named object, ensure the "
            "gripper is open, then use vla_grasp for the contact-rich grasp attempt."
        ),
        success_criteria=(
            "The target object visibly follows the gripper upward and remains stable "
            "between the fingers in both camera views."
        ),
        constraints=(
            "Inspect both wrist and external camera views after every action.",
            "Use VLA only after a safe near-object staging pose is reached.",
            "Do not infer success from gripper position alone.",
        ),
    ),
    2: FrankaTask(
        name="blue_block_into_bowl",
        instruction=(
            "Pick up the blue block and drop it into the bowl using ordinary "
            "motion and gripper tools only."
        ),
        success_criteria=(
            "The blue block is visibly inside the bowl after release, "
            "with the gripper clear of the bowl."
        ),
        constraints=(
            "Do not call vla_grasp or reset the robot.",
            "Keep translation commands at or below 0.02 m per call.",
            "Keep rotation commands at or below 0.15 rad per call.",
            "Use calibrated depth and back_project for metric localization; "
            "do not guess distances from RGB alone.",
            "Inspect both camera views after every action. Stop if localization "
            "or motion feedback is unreliable.",
            "Lift the block clear of the table and bowl rim before transporting "
            "it; release above the bowl interior.",
        ),
    ),
    3: FrankaTask(
        name="blue_block_into_bowl_vla_grasp",
        instruction=(
            "Pick up the blue block and drop it into the bowl. Plan and execute "
            "the approach, transport, and placement with ordinary motion and "
            "gripper tools. Use vla_grasp to grasp the blue block."
        ),
        success_criteria=(
            "The blue block is visibly inside the bowl after release, "
            "with the gripper clear of the bowl."
        ),
        constraints=(
            "Do not reset the robot.",
            "Keep ordinary translation commands at or below 0.02 m per call.",
            "Keep ordinary rotation commands at or below 0.15 rad per call.",
            "Use calibrated depth and back_project for metric localization; "
            "do not guess distances from RGB alone.",
            "Reach a safe near-object staging pose with ordinary motion tools "
            "and open the gripper before using VLA.",
            "Call vla_grasp with prompt 'pick up the blue block' and max_chunks=1. "
            "Inspect both camera views after each call; repeat only while "
            "the grasp is incomplete and the scene remains safe.",
            "If VLA is unavailable or fails, stop instead of substituting "
            "an ordinary-tool grasp.",
            "Confirm the block is held before transporting it. Use ordinary "
            "motion and gripper tools for transport and placement, not VLA.",
            "Inspect both camera views after every action. Stop if localization "
            "or motion feedback is unreliable.",
            "Lift the block clear of the table and bowl rim before transporting "
            "it; release above the bowl interior.",
        ),
    ),
}


def get_franka_task(task_id: int) -> FrankaTask:
    """Return a task by numeric ID with a clear error for unknown IDs."""
    try:
        return FRANKA_TASKS[int(task_id)]
    except (KeyError, ValueError) as exc:
        raise ValueError(
            f"unknown Franka task {task_id!r}; choices are {sorted(FRANKA_TASKS)}"
        ) from exc
