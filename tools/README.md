# Camera viewing from the laptop

`view_real1_cameras.sh` shows what REAL-1's cameras see, in a browser on the
laptop, with ArUco markers outlined and their IDs listed. Use it to check
whether a marker is actually in frame before running a calibration.

```bash
./tools/view_real1_cameras.sh          # opens http://localhost:8420/
```

Ctrl-C stops the remote server and closes the tunnel.

## How it works

The laptop cannot join the robot's DDS graph, so nothing ROS-related runs here.
The script copies `camera_stream_server.py` to REAL-1, runs it there, and
forwards its HTTP port back over SSH. The server subscribes to the camera
topics and re-publishes frames as MJPEG.

## Cameras

With `gen3_complete_system.launch.py` running, three colour streams appear:

| Name | Topic | Camera |
|---|---|---|
| `realsense-color` | `/realsense/camera/color/image_raw` | RealSense D435i |
| `oak-color` | `/global_camera/color/image_raw` | OAK-D, overhead |
| `wrist-color` | `/camera/color/image_raw` | Kinova wrist |

`--include-depth` adds the colorized depth streams (no marker detection on
those). `--list` prints what would be served without starting anything.

## Gotchas

- **ROS domain.** The bringup launch does not export `ROS_DOMAIN_ID`, so the
  cameras publish on **domain 0**, not the 42 used elsewhere in this project.
  The script defaults to 0; override with `--domain N`. It deliberately ignores
  the laptop's own `ROS_DOMAIN_ID` (42), which would find an empty graph.
- **The ROS stack owns the cameras.** While it runs, the RealSense device is
  busy, the OAK will not enumerate, and the arm's RTSP returns 503 — so
  `--mode device` only works with the stack stopped. Auto picks ROS mode
  whenever camera topics are live, which is what you normally want.
- **ArUco dictionaries.** Both `DICT_4X4_50` and `DICT_5X5_250` are scanned,
  since this workspace uses both. A marker printed from one dictionary is
  sometimes also decoded by the other, which is normal — trust the ID that
  matches the dictionary your detector node is configured for.
