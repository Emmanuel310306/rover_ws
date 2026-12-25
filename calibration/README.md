# Calibration files of THIS rover (copied from the original laptop, 25-Dec-2026)

| file | what | where it must be | who puts it there |
|---|---|---|---|
| `camera_mount.yaml` | ZED mount on the rover (tilt down, sideways tilt, height), measured by real_nav's auto calibration on 24-Dec | `~/rover_maps/camera_mount.yaml` | `install.sh` (only if that file is not there yet) |
| `zed/SN29583471.conf` | factory calibration of the ZED 2 camera (serial number 29583471) | `/usr/local/zed/settings/` | `install.sh` (only if not there yet) |

* real_nav measures the camera mount again at every start (`auto_calibrate:=true`) and saves a
  better value itself, so `camera_mount.yaml` is only the starting point.
* The ZED downloads its factory file from Stereolabs the first time it starts (needs internet).
  With this copy it also works without internet.

By hand (instead of install.sh):
```bash
mkdir -p ~/rover_maps && cp -n ~/rover_ws/calibration/camera_mount.yaml ~/rover_maps/
```
```bash
sudo cp -n ~/rover_ws/calibration/zed/*.conf /usr/local/zed/settings/
```
