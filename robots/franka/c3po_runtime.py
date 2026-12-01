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

"""Launch robot-owned bridges while keeping the model endpoint externally owned."""

from __future__ import annotations

import argparse
import sys
from functools import partial
from pathlib import Path
from typing import Any
from urllib.parse import urlparse

from robots.franka.env_client import FrankaEnvClient
from robots.franka.tasks import get_franka_task
from rpent.utils.daemon import ProcessDaemon, pick_free_port
from rpent.utils.rpc import RpcClient
from rpent.utils.rpc.http_rpc import HttpRpcClient


def validate_args(args: argparse.Namespace) -> None:
    """Validate the explicit station configuration before any daemon starts."""
    if not args.robot_config:
        raise ValueError("--env-backend c3po requires --robot-config")
    if args.am_endpoint and urlparse(args.am_endpoint).scheme not in {"ws", "wss"}:
        raise ValueError(
            "c3po --am-endpoint must be an official pi05_droid WebSocket URL"
        )
    from c3po.droid.workstation import load_config

    load_config(args.robot_config)


def spawn_bridge(
    args: argparse.Namespace, output_dir: Path, *, component: str
) -> tuple[ProcessDaemon, RpcClient]:
    """Start one local bridge; the caller registers its ownership immediately."""
    host, port = "127.0.0.1", pick_free_port()
    command = [
        sys.executable,
        "-m",
        "robots.franka.c3po_server",
        "--component",
        component,
        "--host",
        host,
        "--port",
        str(port),
        "--parent-watch",
    ]
    if component == "env":
        command.extend(
            [
                "--robot-config",
                args.robot_config,
                "--task-description",
                get_franka_task(args.task_id).instruction,
            ]
        )
    else:
        command.extend(["--policy-endpoint", args.am_endpoint])
    daemon = ProcessDaemon(
        name=f"franka_c3po_{component}",
        cmd=command,
        log_path=str(output_dir / f"franka_c3po_{component}.log"),
    )
    try:
        daemon.start()
    except BaseException:
        daemon.stop()
        raise
    return daemon, HttpRpcClient(f"http://{host}:{port}")


def connect_env(rpc: RpcClient, task_id: int) -> dict[str, Any]:
    """Attach without a physical reset and expose explicit cancel/resume hooks."""
    env = FrankaEnvClient(rpc, reset_on_connect=False)
    if env.meta.get("backend") != "c3po":
        raise ValueError("--env-backend c3po requires a c3po environment endpoint")
    return {
        "env": env,
        "task_description": get_franka_task(task_id).instruction,
        "cancel_motion": partial(rpc.call, "env.cancel", timeout_s=2.0),
        "resume_motion": partial(rpc.call, "env.resume", timeout_s=2.0),
    }
