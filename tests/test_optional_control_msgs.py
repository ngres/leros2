# Copyright 2026 Nicolas Gres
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

"""Regression tests for the optional ``control_msgs`` dependency."""

import os
import subprocess
import sys
from pathlib import Path

import pytest

PROJECT_ROOT = Path(__file__).parents[1]


def test_factory_import_does_not_require_control_msgs() -> None:
    """Non-gripper components remain usable when control_msgs is absent."""
    script = """
import builtins

real_import = builtins.__import__


def import_without_control_msgs(name, *args, **kwargs):
    if name == "control_msgs" or name.startswith("control_msgs."):
        raise ModuleNotFoundError(
            "No module named 'control_msgs'", name="control_msgs"
        )
    return real_import(name, *args, **kwargs)


builtins.__import__ = import_without_control_msgs

from leros2.components.factory import make_component
from leros2.components.float_array_action import FloatArrayActionComponentConfig

component = make_component(
    FloatArrayActionComponentConfig(topic="/commands", joints=[])
)
assert component.topic == "/commands"
"""
    env = os.environ.copy()
    source_root = str(PROJECT_ROOT / "src")
    env["PYTHONPATH"] = os.pathsep.join(
        value for value in (source_root, env.get("PYTHONPATH")) if value
    )

    result = subprocess.run(
        [sys.executable, "-c", script],
        cwd=PROJECT_ROOT,
        env=env,
        capture_output=True,
        text=True,
        check=False,
    )

    assert result.returncode == 0, result.stderr


def test_gripper_component_explains_missing_control_msgs(monkeypatch) -> None:
    """Selecting the optional component reports how to install its dependency."""
    import leros2.components.parallel_gripper_action as gripper_module
    from leros2.components.joint_state import JointConfig

    def missing_control_msgs(name: str):
        raise ModuleNotFoundError("No module named 'control_msgs'", name="control_msgs")

    monkeypatch.setattr(gripper_module, "import_module", missing_control_msgs)
    config = gripper_module.ParallelGripperActionComponentConfig(
        topic="/gripper", joints=[JointConfig(name="gripper")]
    )

    with pytest.raises(ModuleNotFoundError, match="ros-jazzy-control-msgs"):
        gripper_module.ParallelGripperActionComponent(config)
