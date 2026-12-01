import numpy as np
import csv, os

pts = np.load(os.path.expanduser(
    '~/Documents/_example_output_isaacsim.sensors.experimental.rtx/export_point_cloud/point_cloud.npz'
))['points']
print(f'Points: {pts.shape}')

x, y, z = pts[:,0], pts[:,1], pts[:,2]
dist_mm = np.sqrt(x**2 + y**2 + z**2) * 1000.0

print(f'Distance: {dist_mm.min():.0f} to {dist_mm.max():.0f} mm')
print(f'X range: {x.min():.3f} to {x.max():.3f} m')
print(f'Y range: {y.min():.3f} to {y.max():.3f} m')
print(f'Z range: {z.min():.3f} to {z.max():.3f} m')

# Reconstruct 42x54 grid using emitter index directly
# Points are in emitter order: index i → row i//54, col i%54
H, V = 54, 42
depth_grid = np.full((V, H), 8800.0, dtype=np.float32)

for i in range(min(len(pts), H * V)):
    row = i // H
    col = i % H
    depth_grid[row, col] = float(dist_mm[i])

valid = depth_grid < 8800
print(f'\nValid zones (<8.8m): {valid.sum()} / {H*V}')

# Per-row summary
print(f'\n=== PER-ROW ===')
for r in range(V):
    v = depth_grid[r][depth_grid[r] < 8800]
    if len(v):
        print(f'  Row {r:2d}: {len(v):3d} valid  mean={v.mean():.0f}mm  min={v.min():.0f}  max={v.max():.0f}')

# Auto-detect surfaces
print(f'\n=== SURFACES ===')
for label, lo, hi in [('Floor', 200, 800), ('Cubes', 900, 1150), ('Wall', 1500, 2500)]:
    vals = depth_grid[(depth_grid >= lo) & (depth_grid < hi)]
    if len(vals):
        print(f'  {label:10s} n={len(vals):4d}  mean={vals.mean():.0f}mm  std={vals.std():.1f}mm')

print(f'\n=== EXPECTED ===')
print(f'  Wall:  ~1947mm   White cube: ~1061mm   Black cube: ~1032mm   Floor: ~527mm')

# Save CSV
path = os.path.expanduser('~/isaacsim_l9_data/sim_depthmap_final.csv')
os.makedirs(os.path.dirname(path), exist_ok=True)
with open(path, 'w', newline='') as f:
    w = csv.writer(f)
    for r in range(V):
        w.writerow([f'{depth_grid[r,c]:.1f}' for c in range(H)])
print(f'\nSaved: {path}')