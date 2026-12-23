# Copyright 2026 Husarion S.A.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Gamepad speeds must stay within the drive controller limits of the same model."""

import os

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory


def _load(package, model, name):
    path = os.path.join(get_package_share_directory(package), "config", model, name)
    with open(path) as f:
        return yaml.safe_load(f)["/**"]


@pytest.mark.parametrize("model", ["rosbot", "rosbot_xl"])
@pytest.mark.parametrize(
    "controller, axes",
    [("differential_drive_controller", ["x"]), ("mecanum_drive_controller", ["x", "y"])],
)
def test_joy_scales_within_controller_limits(model, controller, axes):
    # A scale above the limit leaves a dead zone at the end of the stick travel.
    limits = _load("rosbot_controller", model, "controllers.yaml")[controller]
    limits = limits["ros__parameters"]["linear"]
    joy = _load("rosbot_joy", model, "config.yaml")["joy2twist"]["ros__parameters"]
    for scale in ("scale_linear", "scale_linear_turbo"):
        for axis in axes:
            assert joy[scale][axis] <= limits[axis]["max_velocity"], f"{scale}.{axis}"
