import omni.usd
import carb
from pxr import UsdGeom
import math
from isaacsim.util.debug_draw import _debug_draw

dd = _debug_draw.acquire_debug_draw_interface()
dd.clear_lines()
dd.clear_points()

stage = omni.usd.get_context().get_stage()
sensor = stage.GetPrimAtPath("/World/VL53L9CX")

xform = UsdGeom.Xformable(sensor)
m = xform.ComputeLocalToWorldTransform(0)
ox, oy, oz = m[3][0], m[3][1], m[3][2]
r0 = (m[0][0], m[0][1], m[0][2])
r1 = (m[1][0], m[1][1], m[1][2])
r2 = (m[2][0], m[2][1], m[2][2])

az_vals = list(sensor.GetAttribute("omni:sensor:Core:emitterState:s001:azimuthDeg").Get())
el_vals = list(sensor.GetAttribute("omni:sensor:Core:emitterState:s001:elevationDeg").Get())

starts = []
ends = []
colors = []
sizes = []

ray_len = 3.0
step = max(1, len(az_vals) // 64)
green = carb.ColorRgba(0.0, 1.0, 0.0, 1.0)
red = carb.ColorRgba(1.0, 0.0, 0.0, 1.0)

for i in range(0, len(az_vals), step):
    az = math.radians(az_vals[i])
    el = math.radians(el_vals[i])
    lx = math.sin(az) * math.cos(el)
    ly = math.sin(el)
    lz = -math.cos(az) * math.cos(el)
    wx = r0[0]*lx + r0[1]*ly + r0[2]*lz
    wy = r1[0]*lx + r1[1]*ly + r1[2]*lz
    wz = r2[0]*lx + r2[1]*ly + r2[2]*lz
    starts.append(carb.Float3(ox, oy, oz))
    ends.append(carb.Float3(ox+wx*ray_len, oy+wy*ray_len, oz+wz*ray_len))
    colors.append(green)
    sizes.append(1.0)

# 4 corner rays at full range in red
for i in [0, 7, len(az_vals)-8, len(az_vals)-1]:
    if i < len(az_vals):
        az = math.radians(az_vals[i])
        el = math.radians(el_vals[i])
        lx = math.sin(az) * math.cos(el)
        ly = math.sin(el)
        lz = -math.cos(az) * math.cos(el)
        wx = r0[0]*lx + r0[1]*ly + r0[2]*lz
        wy = r1[0]*lx + r1[1]*ly + r1[2]*lz
        wz = r2[0]*lx + r2[1]*ly + r2[2]*lz
        starts.append(carb.Float3(ox, oy, oz))
        ends.append(carb.Float3(ox+wx*8.8, oy+wy*8.8, oz+wz*8.8))
        colors.append(red)
        sizes.append(2.0)

dd.draw_lines(starts, ends, colors, sizes)
print(f"Drew {len(starts)} rays from ({ox:.2f}, {oy:.2f}, {oz:.2f})")
print("Green = 3m sample rays, Red = 8.8m corner rays (FoV boundary)")
