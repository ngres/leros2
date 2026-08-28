# Copyright 2025 Nicolas Gres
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
from dataclasses import dataclass
from importlib import import_module
from typing import Any

from leros2.components.common import ActionClientComponent, ActionComponentConfig
from leros2.components.common.base import BaseComponentConfig
from leros2.components.joint_state import JointConfig


@dataclass
@BaseComponentConfig.register_subclass("parallel_gripper_action")
class ParallelGripperActionComponentConfig(ActionComponentConfig):
    joints: list[JointConfig]


class ParallelGripperActionComponent(
    ActionClientComponent[ParallelGripperActionComponentConfig, Any]
):
    def __init__(self, config: ParallelGripperActionComponentConfig):
        try:
            action_module = import_module("control_msgs.action")
        except ModuleNotFoundError as exc:
            if exc.name not in {"control_msgs", "control_msgs.action"}:
                raise
            raise ModuleNotFoundError(
                "parallel_gripper_action requires the ROS 2 control_msgs package. "
                "Install it for your ROS distribution (for example, "
                "'sudo apt install ros-jazzy-control-msgs')."
            ) from exc

        parallel_gripper_command = action_module.ParallelGripperCommand
        super().__init__(config, parallel_gripper_command)

    @property
    def features(self) -> dict[str, type | tuple[type, ...]]:
        features: dict[str, type | tuple[type, ...]] = {}

        for joint in self._config.joints:
            features[f"{joint.name}.pos"] = float

        return features

    def to_goal(self, action: dict[str, Any]) -> Any:
        msg = self._msg_type.Goal()

        msg.command.name = []
        msg.command.position = []

        for joint in self._config.joints:
            joint_value = action[f"{joint.name}.pos"]
            if joint_value is None:
                raise ValueError(f"Gripper Joint '{joint.name}' not found in action.")
            msg.command.name.append(joint.name)
            msg.command.position.append(joint.unnormalize(joint_value))

        return msg
