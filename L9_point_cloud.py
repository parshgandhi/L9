# SPDX-FileCopyrightText: Copyright (c) 2020-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Export a point cloud from a Lidar sensor to a file."""

import argparse
import os
from typing import Any

from isaacsim import SimulationApp

output_dir = os.path.join(os.getcwd(), "_example_output_isaacsim.sensors.experimental.rtx", "export_point_cloud")

parser = argparse.ArgumentParser(description="Export a point cloud from a Lidar sensor to a file.")
parser.add_argument(
    "--output-file",
    type=str,
    default=os.path.join(output_dir, "point_cloud.npz"),
    help="File to write the point cloud to.",
)
parser.add_argument(
    "--max-frames",
    type=int,
    default=0,
    help="Optional maximum number of simulation frames to wait for a valid point cloud. Use 0 to wait until one arrives.",
)
parser.add_argument("--headless", default=False, action="store_true", help="Run in headless mode.")
args, _ = parser.parse_known_args()

# Launch the app before importing simulation-dependent modules.
simulation_app = SimulationApp(
    {
        "headless": args.headless,
        "extra_args": [
            "--/app/sensors/nv/lidar/enableRtxReflectanceInformation=true",
            "--/app/sensors/nv/lidar/enableAdditionalRtxReturnInformation=true",
        ],
    }
)

# Create the example output directory used by the other sensor examples.
os.makedirs(output_dir, exist_ok=True)

import isaacsim.core.experimental.utils.app as app_utils
import numpy as np
import omni
import omni.replicator.core as rep
import omni.usd
from isaacsim.core.experimental.utils.stage import is_stage_loading, open_stage
from isaacsim.sensors.experimental.rtx import Lidar, LidarSensor, parse_generic_model_output_data
from omni.replicator.core import Writer

# Resolve the point cloud path and create its parent directory for custom overrides.
output_file = os.path.abspath(args.output_file)
os.makedirs(os.path.dirname(output_file), exist_ok=True)

# =============================================================================
# LOAD ENVIRONMENT
# =============================================================================
# Locate and load the room scene for the lidar to scan.
omni.usd.get_context().open_stage("/home/parsh/Documents/L9/room_2.usd")
while is_stage_loading():
    simulation_app.update()
print("Scene loaded")

# =============================================================================
# CREATE L9 USING THE NEW EXPERIMENTAL API
# =============================================================================
# ``Lidar.create()`` is a factory method that creates an OmniLidar prim from a
# named configuration. Available configs include:
#   - Example_Rotary: A basic rotating lidar (360 deg horizontal scan)
#   - Example_Solid_State: A solid-state lidar (limited FOV, no rotation)
#   - Vendor-specific configs: OS0, OS1, OS2 (Ouster), HESAI_XT32_SD10, etc.
#
# The ``translations`` parameter positions the lidar in local frame coordinates.
usd_path = "/mnt/sharedhdd/isaac_sim/isaacsim-6.1.0/extscache/omni.sensors.nv.common-3.0.0+00c488ae.lx64.r.cp312/data/lidar/VL53L9CX.usda"
lidar = Lidar.create(
    path="/World/VL53L9CX",
    usd_path=usd_path,
    translations=np.array([[0.0, 0.0, 0.1651]]),
    orientations=np.array([[1.0, 0.0, 0.0, 0.0]]),
    tick_rate=60.0,
    aux_output_level='FULL'
)

print(f"Created L9 at {lidar.paths[0]} with config '{usd_path}'")

# =============================================================================
# TEST THE L9 CONFIG LOADS PROPERLY
# =============================================================================
stage = omni.usd.get_context().get_stage()
prim = stage.GetPrimAtPath("/World/VL53L9CX")
print(f"\n=== SENSOR DIAGNOSTIC ===")
for name in [
    "omni:sensor:Core:scanType",
    "omni:sensor:Core:numberOfEmitters",
    "omni:sensor:Core:farRangeM",
    "omni:sensor:Core:nearRangeM",
    "omni:sensor:Core:scanRateBaseHz",
    "omni:sensor:Core:auxType",
    "omni:sensor:Core:intensityProcessing"
]:
    attr = prim.GetAttribute(name)
    print(f"  {name.split(':')[-1]:25s} = {attr.Get() if attr.IsValid() else 'NOT SET'}")

# Check emitter azimuth range
az_attr = prim.GetAttribute("omni:sensor:Core:emitterState:s001:azimuthDeg")
if az_attr.IsValid():
    az = az_attr.Get()
    print(f"  azimuthDeg:               min={min(az):.1f}  max={max(az):.1f}  count={len(az)}")
else:
    print(f"  azimuthDeg:               NOT SET")

# =============================================================================
# CREATE L9 SENSOR FOR RUNTIME
# =============================================================================
sensor = LidarSensor(lidar, annotators=[])

# =============================================================================
# RUN SIMULATION
# =============================================================================
class LidarPointCloudDiskWriter(Writer):
    """Write the first valid Cartesian Lidar point cloud to disk.

    Args:
        output_file: Destination for the compressed point-cloud archive.
    """

    def __init__(self, output_file: str = "point_cloud.npz") -> None:
        self.data_structure = "renderProduct"
        self.annotators = [rep.annotators.get("GenericModelOutput")]
        self.output_file = os.path.abspath(output_file)
        self.capture_count = 0

    def write(self, data: dict[str, Any]) -> None:
        if self.capture_count > 0 or "renderProducts" not in data:
            return

        for _rp_name, rp_data in data["renderProducts"].items():
            gmo_raw = rp_data.get("GenericModelOutput")
            if isinstance(gmo_raw, dict):
                gmo_raw = gmo_raw.get("data")
            gmo = parse_generic_model_output_data(gmo_raw)
            if gmo.numElements > 100:
                # Discover all available fields
                save_dict = {}
                print(f"\n=== GMO FIELDS (numElements={gmo.numElements}) ===")
                for attr in sorted(dir(gmo)):
                    if attr.startswith('_'):
                        continue
                    val = getattr(gmo, attr)
                    if callable(val):
                        continue
                    if hasattr(val, '__len__') and len(val) > 0:
                        arr = np.asarray(val, dtype=np.float32)
                        save_dict[attr] = arr
                        print(f"  {attr:30s} len={len(val):6d}  "
                            f"min={arr.min():.4f}  max={arr.max():.4f}")
                    elif not hasattr(val, '__len__'):
                        print(f"  {attr:30s} = {val}")

                # Always save XYZ as 'points' for backward compatibility
                save_dict['points'] = np.ascontiguousarray(
                    np.column_stack((gmo.x, gmo.y, gmo.z)), dtype=np.float32
                )

                np.savez(self.output_file, **save_dict)
                self.capture_count += 1
                print(f"\nSaved {len(save_dict)} arrays to {self.output_file}")
                print(f"Keys: {list(save_dict.keys())}")
                break


# Register and attach the disk writer to the lidar sensor.
rep.WriterRegistry.register(LidarPointCloudDiskWriter)
writer = sensor.attach_writer("LidarPointCloudDiskWriter", output_file=output_file)

# Run the simulation until a cloud is captured or the optional frame limit is reached.
app_utils.play()

frames_waited = 0
while simulation_app.is_running():
    if writer.capture_count:
        break

    if args.max_frames > 0 and frames_waited >= args.max_frames:
        print(f"No valid point cloud received after {frames_waited} simulation frames.")
        break

    simulation_app.update()
    frames_waited += 1

# Stop playback and close the app.
app_utils.stop()
simulation_app.close()
