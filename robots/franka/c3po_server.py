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

"""Thin Franka RPC adapters over workstation-owned c3po DROID integration."""

from __future__ import annotations

import argparse
from contextlib import closing
from typing import Any

import numpy as np

from robots.franka.env_server import FrankaEnvFacade
from rpent.robots.components.am_facade_base import BaseVLAFacade


class C3poBackend:
    """Map c3po measurements and operations into existing Franka tool contracts."""

    def __init__(self, station: Any, task_description: str) -> None:
        self.station = station
        self.task_description = task_description
        self._camera_meta: dict[str, Any] | None = None

    def get_env_meta(self) -> dict[str, Any]:
        """Describe normalized DROID actions and explicit reset behavior."""
        return {
            "backend": "c3po",
            "action_dim": 8,
            "action_space": "droid_normalized_joint_velocity_gripper_position",
            "control_rate": 15,
            "reset_on_connect": False,
            "policy_config": "pi05_droid",
        }

    def get_robot_state(self) -> dict[str, Any]:
        """Return current joints and TCP pose in panda_link0, with xyzw orientation."""
        from c3po.droid.controller import DQ, GRIPPER, Q
        from c3po.droid.geometry import pose7

        obs = self.station.controller.snapshot()
        return {
            "raw_base_state": {
                "tcp_pose": pose7(self.station.kinematics.fk(obs[Q])).tolist(),
                "q": obs[Q].tolist(),
                "dq": obs[DQ].tolist(),
                "gripper_position": obs[GRIPPER].tolist(),
            },
            "state_frame": "panda_link0",
            "tcp_source": self.station.config["tcp_source"],
        }

    def get_observation(self) -> dict[str, Any]:
        """Expose wrist/exterior RGB-D and eight measured DROID state values."""
        from c3po.droid.controller import GRIPPER, Q

        capture = self.station.observe()
        wrist, exterior = capture["views"]["wrist"], capture["views"]["exterior"]
        self._camera_meta = {
            "observation_camera_map": {"main": "wrist", "extra_0": "exterior"},
            "robot_state_synchronized": False,
            "depth_unit": "metres",
            "cameras": {
                role: {
                    "intrinsic_K": view["K"].tolist(),
                    "capture": view["capture"],
                    "calibration": view["calibration"],
                    "depth_source": "fastfs",
                }
                for role, view in capture["views"].items()
            },
        }
        state = capture["state"]
        return {
            "main_images": wrist["rgb"],
            "extra_view_images": exterior["rgb"][None],
            "main_depths": wrist["depth_m"],
            "extra_view_depths": exterior["depth_m"][None],
            "states": np.concatenate([state[Q], state[GRIPPER]]).astype(np.float32),
            "task_descriptions": self.task_description,
        }

    def get_camera_meta(self) -> dict[str, Any] | None:
        """Return intrinsics for the last captured RGB-D artifacts."""
        return self._camera_meta

    def reset(self) -> dict[str, Any]:
        """Explicitly move home, preserving the current gripper target."""
        self.station.home()
        return self.get_observation()

    def move_delta(self, delta_xyz: np.ndarray) -> dict[str, Any]:
        """Delegate base-frame translation and measured goal verification."""
        return self.station.move_delta(delta_xyz)

    def rotate_delta(self, delta_rpy: np.ndarray) -> dict[str, Any]:
        """Delegate base-frame rotation and measured goal verification."""
        return self.station.rotate_delta(delta_rpy)

    def set_gripper(self, *, open: bool) -> dict[str, Any]:
        """Command a bounded gripper actuation while holding the arm."""
        count = self.station.controller.set_gripper(open=open)
        return {"ok": True, "steps": count, "gripper_target": 0.0 if open else 1.0}

    def chunk_step(
        self, actions: np.ndarray, *, return_all_frames: bool = False
    ) -> dict[str, Any]:
        """Execute one DROID chunk; execution completion does not certify grasp success."""
        if return_all_frames:
            raise ValueError(
                "c3po returns a fresh final observation, not per-action RGB-D"
            )
        count = self.station.controller.execute_chunk(
            actions, horizon=self.station.config["execute_horizon"]
        )
        return {
            "observation": self.get_observation(),
            "steps": count,
            "terminated": False,
            "truncated": False,
            "info": {"execution_completed": True, "task_success": None},
        }


class C3poEnvFacade(FrankaEnvFacade):
    """Keep cancellation independent of the RPC motion dispatch lock."""

    def _dispatch_nosession(self, method: str, args: tuple, kwargs: dict) -> Any:
        # State snapshots have their own lock and must not wait for motion.
        if method == "env.get_robot_state":
            return self._rpc[method](*args, **kwargs)
        if method == "env.cancel":
            self._backend.station.controller.cancel()
            return {"ok": True}
        if method == "env.resume":
            self._backend.station.controller.resume()
            return {"ok": True}
        return super()._dispatch_nosession(method, args, kwargs)


class OpenPIDroidFacade(BaseVLAFacade):
    """Bridge RPent's batched Franka RPC to official OpenPI WebSocket inputs."""

    def __init__(self, policy: Any) -> None:
        self.policy = policy
        super().__init__(model_meta={"policy_config": "pi05_droid"})

    def predict(
        self, obs: dict[str, Any], options: dict[str, Any] | None = None
    ) -> np.ndarray:
        """Return a single batch of normalized DROID actions, shaped [1,T,8]."""
        from c3po.droid.policy import policy_observation

        del options
        states = np.asarray(obs["states"])
        wrist = np.asarray(obs["main_images"])
        exterior = np.asarray(obs["extra_view_images"])
        if states.shape != (1, 8) or wrist.ndim != 4 or wrist.shape[0] != 1:
            raise ValueError("Expected one Franka observation with eight DROID states")
        if exterior.ndim != 5 or exterior.shape[:2] != (1, 1):
            raise ValueError("Expected one batch containing one external RGB view")
        prompt = obs["task_descriptions"]
        if not isinstance(prompt, list) or len(prompt) != 1:
            raise ValueError("Expected one task description")
        observation = policy_observation(
            exterior=exterior[0, 0],
            wrist=wrist[0],
            joints=states[0, :7],
            gripper=states[0, 7:8],
            prompt=prompt[0],
        )
        return self.policy.infer(observation)[None]


def main() -> None:
    """Serve one c3po environment or one bridge to an external OpenPI model."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--component", choices=("env", "vla"), required=True)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=0)
    parser.add_argument("--robot-config")
    parser.add_argument("--task-description", default="")
    parser.add_argument("--policy-endpoint")
    parser.add_argument("--parent-watch", action="store_true")
    args = parser.parse_args()

    if args.component == "env":
        if not args.robot_config:
            parser.error("--component env requires --robot-config")
        from c3po.droid.workstation import DroidWorkstation, load_config

        resource = DroidWorkstation(load_config(args.robot_config))
    else:
        if not args.policy_endpoint:
            parser.error("--component vla requires --policy-endpoint")
        from c3po.droid.policy import OpenPIDroidPolicy

        resource = OpenPIDroidPolicy(args.policy_endpoint)
    with closing(resource):
        if args.component == "env":
            facade = C3poEnvFacade(C3poBackend(resource, args.task_description))
        else:
            facade = OpenPIDroidFacade(resource)
        facade.serve(
            transport="http",
            host=args.host,
            port=args.port,
            parent_watch=args.parent_watch,
        )


if __name__ == "__main__":
    main()
