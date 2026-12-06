# NYUSH Sentry Console

Add **NYUSH Sentry Console** to a Foxglove layout. The console has three workspaces:

- **Map & Navigation** shows the live ROS occupancy grid and same-frame paths. Open the native Foxglove 3D view for the available LiDAR clouds and the 2D Pose tool. A separate action in the console confirms a staged goal.
- **Logs** shows actual and target wheel RPM, power, voltage, and process messages. Filter the log by source or search its text.
- **WASD** shows the chassis control lease, direction controls, and per-wheel feedback. The standalone demo includes a local Head Yaw preview.

The standalone demo uses simulated scans and signals. It can display the scan returns separately from the derived 2D occupancy grid and 3D voxels.

Build both deliverables from this directory:

```sh
npm ci
npm run check
npm run package
python3 scripts/build-demo.py
```

See the project checkout's `ros2_ws/foxglove/README.md` for the gateway setup.
