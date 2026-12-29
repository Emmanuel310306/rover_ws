"""
align_view: window with the live camera picture while the rover looks for the start tags
(tag_align:=true). Green frame = tag it sees. Bottom line = what the rover is doing.
Red text = no picture / scrambled picture (USB cable). Only shows, never drives.
Stays open afterwards as a camera window; close it with the X or the Q key.

    ros2 run rover_navigation align_view        # also works on its own while real_nav runs
"""
import time

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from rover_navigation.arena_align import scrambled
from rover_navigation.drive_camera import to_bgr
from rover_navigation.tag_pose import TagSolver
from rover_navigation import zed_names

NAME = 'START ALIGNMENT - camera'
GREEN, RED, WHITE, YELLOW = (0, 230, 0), (0, 0, 255), (255, 255, 255), (0, 220, 255)


class AlignView(Node):
    def __init__(self):
        super().__init__('align_view')
        g = lambda n, v: self.declare_parameter(n, v).value
        tags = g('tags_file', '')
        if not tags:
            import os
            from ament_index_python.packages import get_package_share_directory
            tags = os.path.join(get_package_share_directory('rover_navigation'), 'config', 'start_tags.yaml')
        self.solver = TagSolver(tags)
        self.img, self.t_img, self.status = None, None, 'waiting for the camera ...'
        self.create_subscription(Image, g('image_topic', zed_names.rgb_image()),
                                 self.on_image, QoSProfile(depth=1, reliability=qos_profile_sensor_data.reliability))
        self.create_subscription(String, '/arena_align/status', lambda m: setattr(self, 'status', m.data),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def on_image(self, m):
        self.img, self.t_img = m, time.monotonic()

    def frame(self):
        w, h = 960, 540
        pic = to_bgr(self.img) if self.img is not None else None
        big = ''
        if pic is None:
            pic, head, colour = np.full((h, w, 3), 50, np.uint8), 'NO CAMERA PICTURE YET', RED
        else:
            gray = cv2.cvtColor(pic, cv2.COLOR_BGR2GRAY)
            k = w / pic.shape[1]
            h = int(pic.shape[0] * k)
            if scrambled(gray):
                seen, head, colour = {}, 'PICTURE SCRAMBLED', RED
                big = 'Push the ZED plug in / other USB 3 port or cable'
            else:
                seen = self.solver.detect(gray)
                head = 'SEES TAG ' + ', '.join(map(str, sorted(seen))) if seen else 'no tag in the picture'
                colour = GREEN if seen else YELLOW
            pic = cv2.resize(pic, (w, h), interpolation=cv2.INTER_AREA)
            for i, c in seen.items():
                q = (c * k).round().astype(np.int32)
                cv2.polylines(pic, [q.reshape(-1, 1, 2)], True, GREEN, 3)
                cv2.putText(pic, f'TAG {i}', tuple(int(v) for v in q.min(0) - (0, 8)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, GREEN, 2)
            if time.monotonic() - self.t_img > 2.0:
                head, colour = f'CAMERA PICTURE STOPPED {time.monotonic() - self.t_img:.0f} s AGO', RED
                big = 'Is the ZED still plugged in (USB 3)?'
        bar = np.zeros((84, w, 3), np.uint8)
        cv2.putText(bar, head, (12, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, colour, 2)
        done, bad = self.status.startswith('ARENA ALIGNED'), 'FAILED' in self.status
        lines = [self.status[:88], self.status[88:180]]
        for n, x in enumerate(lines):
            cv2.putText(bar, x, (12, 56 + 20 * n), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                        GREEN if done else RED if bad else WHITE, 1)
        if big:
            cv2.putText(pic, big, (30, h // 2), cv2.FONT_HERSHEY_SIMPLEX, 1.0, RED, 3)
        return np.vstack([pic, bar])


def main():
    rclpy.init()
    n = AlignView()
    try:
        cv2.namedWindow(NAME, cv2.WINDOW_AUTOSIZE)
        while rclpy.ok():
            end = time.monotonic() + 0.1                   # ~8 pictures a second are enough
            while time.monotonic() < end:
                rclpy.spin_once(n, timeout_sec=0.02)
            cv2.imshow(NAME, n.frame())
            if cv2.waitKey(1) & 0xFF in (ord('q'), ord('Q')) \
                    or cv2.getWindowProperty(NAME, cv2.WND_PROP_VISIBLE) < 1:
                break
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:                                      # noqa: BLE001  Ctrl+C in the middle of a wait
        if rclpy.ok():
            raise
    finally:
        cv2.destroyAllWindows()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
