from isaacsim import SimulationApp
simulation_app = SimulationApp({"headless": True})

from pxr import Usd, UsdGeom, Sdf

# Open the original USD
src_path = "/mnt/sharedhdd/isaac_sim/isaacsim-6.1.0/extscache/omni.sensors.nv.common-3.0.0+00c488ae.lx64.r.cp312/data/lidar/VL53L9CX.usd"
src_stage = Usd.Stage.Open(src_path)

# Create a new clean stage
dst_path = "/mnt/sharedhdd/isaac_sim/isaacsim-6.1.0/extscache/omni.sensors.nv.common-3.0.0+00c488ae.lx64.r.cp312/data/lidar/VL53L9CX_clean.usd"
dst_stage = Usd.Stage.CreateNew(dst_path)

# Copy only the OmniLidar prim
src_lidar = src_stage.GetPrimAtPath("/OmniLidar")
print(f"Source prim: {src_lidar.GetPath()} [{src_lidar.GetTypeName()}]")

# Use SdfCopySpec to copy the prim with all its attributes
Sdf.CopySpec(
    src_stage.GetRootLayer(), Sdf.Path("/OmniLidar"),
    dst_stage.GetRootLayer(), Sdf.Path("/OmniLidar"),
)

# Set the OmniLidar as the defaultPrim
dst_stage.SetDefaultPrim(dst_stage.GetPrimAtPath("/OmniLidar"))

# Set stage meters
UsdGeom.SetStageMetersPerUnit(dst_stage, 1.0)
UsdGeom.SetStageUpAxis(dst_stage, UsdGeom.Tokens.z)

# Verify
print(f"\n=== Clean USD structure ===")
for prim in dst_stage.Traverse():
    print(f"  {prim.GetPath()}  [{prim.GetTypeName()}]")
print(f"DefaultPrim: {dst_stage.GetDefaultPrim().GetPath()}")

dst_stage.Save()
print(f"\nSaved: {dst_path}")

simulation_app.close()