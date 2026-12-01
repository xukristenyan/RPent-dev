#!/usr/bin/env bash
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

# Execute task 2 on the configured DROID workstation; this moves the robot.
set -euo pipefail
rpent_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$rpent_root"
exec "${RPENT_PYTHON:-$rpent_root/.venv-droid/bin/python}" -m rpent.cli.main \
  --robot franka --env-backend c3po --task-id 2 \
  --robot-config "${RPENT_ROBOT_CONFIG:-$rpent_root/../c3po/config/droid/local/robot.yaml}" \
  --planner api --model google:gemini-4-argon --reasoning-effort low \
  "$@"
