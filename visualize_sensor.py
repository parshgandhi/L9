# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
# http://www.apache.org/licenses/LICENSE-2.0
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from isaacsim import SimulationApp

simulation_app = SimulationApp({
    "headless": False,
    "enable_motion_bvh": True,
    "extra_args": [
        "--/app/hydraEngine/waitIdle=1",
        "--/app/updateOrder/checkForHydraRenderComplete=1000",
        "--/exts/isaacsim.ros2.bridge/publish_multithreading_disabled=1",
    ],
})

import carb
import omni
import omni.kit.viewport.utility
import omni.replicator.core as rep
from isaacsim.core.api import SimulationContext
from isaacsim.core.utils.stage import open_stage, is_stage_loading, add_reference_to_stage
from isaacsim.core.utils.extensions import enable_extension
from isaacsim.storage.native import get_assets_root_path
from isaacsim.sensors.rtx import get_gmo_data
from pxr import Gf, Usd

assets_root_path = get_assets_root_path()

# Set to "lidar" or "radar" as appropriate
SENSOR_MODALITY = "lidar"
# Specify path to custom test scene if desired; path can be local or remote
# By default, we use the full_warehouse.usd scene
TEST_SCENE = assets_root_path + "/Isaac/Environments/Simple_Warehouse/full_warehouse.usd"
# Specify path to RTX Lidar or Radar USD
RTX_SENSOR_USD = assets_root_path + "/Isaac/Sensors/SICK/picoScan150/SICK_picoScan150.usd"
# Prim path at which RTX Sensor USD will be added to the scene
RTX_SENSOR_PRIM_PATH = "/sensor"
# Variant to use for the RTX Sensor, if applicable (None for default variant)
RTX_SENSOR_VARIANT = "Profile_1"


# enable debug draw extensions
enable_extension("isaacsim.util.debug_draw")

simulation_app.update()

# Load the test scene
open_stage(assets_root_path + "/Isaac/Environments/Simple_Warehouse/full_warehouse.usd")
while is_stage_loading():
    simulation_app.update()

# Add the RTX Sensor USD to the scene as a reference
desired_prim_type = f"Omni{SENSOR_MODALITY.capitalize()}"
prim = add_reference_to_stage(
    usd_path=RTX_SENSOR_USD,
    prim_path=RTX_SENSOR_PRIM_PATH,
    prim_type=desired_prim_type if RTX_SENSOR_USD.endswith(".usda") else "Xform",
)
# Select the variant, if applicable
if RTX_SENSOR_VARIANT:
    variant_set = prim.GetVariantSet("sensor")
    if len(variant_set.GetVariantNames()) == 0:
        carb.log_warn(
            f"Variant set 'sensor' for Omni{SENSOR_MODALITY.capitalize()} at {RTX_SENSOR_PRIM_PATH} does not contain any variants."
        )
    elif not variant_set.SetVariantSelection(RTX_SENSOR_VARIANT):
        carb.log_warn(
            f"Variant '{RTX_SENSOR_VARIANT}' not found for Omni{SENSOR_MODALITY.capitalize()} at {RTX_SENSOR_PRIM_PATH}. Mismatch between allowed variant list and available variants."
        )
# If necessary, traverse children of referenced asset to find OmniSensor prim
# Note: if multiple children of the referenced asset are OmniSensor types, this will select the first one
if prim.GetTypeName() == "Xform":
    for child in Usd.PrimRange(prim):
        if child.GetTypeName() == desired_prim_type:
            carb.log_info(f"Using {desired_prim_type} prim at path {child.GetPath()}")
            prim = child
sensor_prim = prim

# Create a render product for the sensor
hydra_texture = rep.create.render_product(sensor_prim.GetPath(), [1, 1], name="Isaac")

simulation_app.update()

# Create the debug draw pipeline in the post process graph
if SENSOR_MODALITY == "lidar":
    writer = rep.writers.get("RtxLidar" + "DebugDrawPointCloud" + "Buffer")
elif SENSOR_MODALITY == "radar":
    writer = rep.writers.get("RtxRadar" + "DebugDrawPointCloud")
else:
    raise ValueError(f"Invalid sensor modality: {SENSOR_MODALITY}")
writer.attach([hydra_texture])

# Attach the GenericModelOutput annotator to the render product to collect raw sensor data
# (point cloud, metadata, etc.)
annotator = rep.AnnotatorRegistry.get_annotator("GenericModelOutput")
annotator.attach([hydra_texture])

simulation_app.update()

timeline = omni.timeline.get_timeline_interface()
timeline.play()

while simulation_app.is_running():
    simulation_app.update()
    gmo_data = get_gmo_data(annotator.get_data())
    # print(gmo_data) - this can be modified to analyze the data as needed

timeline.stop()
simulation_app.close()