# Calibration files of THIS rover (last update 29-Dec-2026)

| file | what | where it must be | who puts it there |
|---|---|---|---|
| `camera_mount.yaml` | ZED mount on the rover (tilt down, sideways tilt, height), measured by real_nav's auto calibration on 29-Dec: tilt 19.1 deg down, 0.8 deg sideways, height 0.666 m (27-Dec: 16.4 deg, 24-Dec: 12.1 deg) | `~/rover_maps/camera_mount.yaml` | `install.sh` (only if that file is not there yet) |
| `wheel_scale.yaml` | encoder distance x **1.104** = real distance, **tape-measured** with `calibrate_distance` over 7.56 m on 27-Dec. Measure again: `ros2 run rover_navigation calibrate_distance`, then `cp ~/rover_maps/wheel_scale.yaml ~/rover_ws/calibration/` and commit | `~/rover_maps/wheel_scale.yaml` | `install.sh` (if not there yet, or if the one there is not tape-measured - the old one is kept as `.bak`) |
| `zed/SN29583471.conf` | factory calibration of the ZED 2 camera (serial number 29583471) | `/usr/local/zed/settings/` | `install.sh` (only if not there yet) |

* real_nav measures the camera mount again at every start (`auto_calibrate:=true`) and saves a
  better value itself, so `camera_mount.yaml` is only the starting point. The same goes for
  `wheel_scale.yaml` (measured again while the rover drives straight - unless it was
  tape-measured with `calibrate_distance`: then it is kept and only checked).
* The ZED downloads its factory file from Stereolabs the first time it starts (needs internet).
  With this copy it also works without internet.

By hand (instead of install.sh):
```bash
mkdir -p ~/rover_maps && cp -n ~/rover_ws/calibration/{camera_mount,wheel_scale}.yaml ~/rover_maps/
```
```bash
sudo cp -n ~/rover_ws/calibration/zed/*.conf /usr/local/zed/settings/
```
