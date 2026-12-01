import numpy as np

pts = np.load('/home/parsh/Documents/_example_output_isaacsim.sensors.experimental.rtx/export_point_cloud/point_cloud.npz')['points']

# Option 1: Rerun
try:
    import rerun as rr
    rr.init("L9_pointcloud", spawn=True)
    rr.log("point_cloud", rr.Points3D(pts, radii=0.005))
    # Also log the sensor origin
    rr.log("sensor", rr.Points3D([[0, 0, 0]], colors=[[255, 0, 0]], radii=0.02))
    print("Opened in Rerun")
    input("Press Enter to close...")
except ImportError:
    print("Rerun not installed. Install with: pip3 install rerun-sdk")
    print("Falling back to matplotlib...")
    
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d import Axes3D

    fig = plt.figure(figsize=(12, 5))
    
    # 3D scatter
    ax1 = fig.add_subplot(121, projection='3d')
    dist = np.sqrt(pts[:,0]**2 + pts[:,1]**2 + pts[:,2]**2)
    sc = ax1.scatter(pts[:,0], pts[:,1], pts[:,2], c=dist, s=1, cmap='viridis')
    ax1.set_xlabel('X (m)')
    ax1.set_ylabel('Y (m)')
    ax1.set_zlabel('Z (m)')
    ax1.set_title('L9 Point Cloud (colour = distance)')
    plt.colorbar(sc, ax=ax1, label='Distance (m)')
    
    # Top-down view
    ax2 = fig.add_subplot(122)
    ax2.scatter(pts[:,0], pts[:,1], c=dist, s=1, cmap='viridis')
    ax2.set_xlabel('X (m)')
    ax2.set_ylabel('Y (m)')
    ax2.set_title('Top-down view')
    ax2.set_aspect('equal')
    ax2.plot(0, 0, 'r+', markersize=15, label='Sensor')
    ax2.legend()
    
    plt.tight_layout()
    plt.savefig('/home/parsh/Documents/L9/L9_pointcloud.png', dpi=150)
    plt.show()
    print("Saved: ~/isaacsim_l9_data/L9_pointcloud.png")