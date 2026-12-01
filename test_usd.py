from isaacsim import SimulationApp
simulation_app = SimulationApp({"headless": True})

from pxr import Usd
import os

# Check our VL53L9CX USD
vl53_path = "/mnt/sharedhdd/isaac_sim/isaacsim-6.1.0/extscache/omni.sensors.nv.common-3.0.0+00c488ae.lx64.r.cp312/data/lidar/VL53L9CX_clean.usd"
stage = Usd.Stage.Open(vl53_path)
print("=== VL53L9CX.usd structure ===")
for prim in stage.Traverse():
    print(f"  {prim.GetPath()}  [{prim.GetTypeName()}]")

# List all lidar USD files
sensor_dir = os.path.dirname(vl53_path)
print(f"\nFiles in {sensor_dir}:")
for f in sorted(os.listdir(sensor_dir)):
    print(f"  {f}")

# Compare with a working lidar USD
for f in sorted(os.listdir(sensor_dir)):
    if f.endswith(".usd") and "VL53" not in f:
        other_path = os.path.join(sensor_dir, f)
        stage2 = Usd.Stage.Open(other_path)
        print(f"\n=== {f} structure ===")
        for prim in stage2.Traverse():
            print(f"  {prim.GetPath()}  [{prim.GetTypeName()}]")
        break

# Check supported configs
from isaacsim.sensors.experimental.rtx import SUPPORTED_LIDAR_CONFIGS
print("\n=== SUPPORTED CONFIGS ===")
for path, variants in SUPPORTED_LIDAR_CONFIGS.items():
    print(f"  {path}")

simulation_app.close()