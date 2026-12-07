#!/usr/bin/env python3
"""Publish the B2W front camera's JPEG samples and a smaller RViz image."""
import io
import time

from PIL import Image as PillowImage, UnidentifiedImageError
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, Image
from unitree_api.msg import Request, Response


class FrontCamera(Node):
    def __init__(self):
        super().__init__('h20_front_camera')
        self.requests = self.create_publisher(Request, '/api/front_videohub/request', 1)
        self.create_subscription(Response, '/api/front_videohub/response', self.receive, 2)
        self.original = self.create_publisher(CompressedImage, '/b2w_camera/front/compressed', 2)
        self.preview = self.create_publisher(Image, '/b2w_camera/front/image', 2)
        self.request_id = None
        self.sent_at = 0.0
        self.frames = 0
        self.create_timer(1 / 6, self.request)

    def request(self):
        now = time.monotonic()
        if self.request_id is not None and now - self.sent_at < 1.5:
            return
        if self.request_id is not None:
            self.get_logger().warning('Front camera response timed out', throttle_duration_sec=10.)
        if not self.requests.get_subscription_count():
            return
        message = Request()
        message.header.identity.api_id = 1001  # FrontVideoClient.GetImageSample
        self.request_id = message.header.identity.id = time.monotonic_ns()
        self.sent_at = now
        self.requests.publish(message)

    def receive(self, response):
        identity = response.header.identity
        if identity.api_id != 1001 or identity.id != self.request_id:
            return
        self.request_id = None
        if response.header.status.code:
            self.get_logger().warning(f'Front camera returned {response.header.status.code}',
                                      throttle_duration_sec=10.)
            return
        stamp = self.get_clock().now().to_msg()  # Snapshot API has no exposure timestamp.
        jpeg = response.binary.tobytes()
        try:
            with PillowImage.open(io.BytesIO(jpeg)) as frame:
                if frame.format != 'JPEG':
                    raise ValueError('Expected JPEG')
                full_size = frame.size
                frame.draft('RGB', (320, 180))
                frame.thumbnail((320, 180))
                rgb = frame.convert('RGB')
        except (UnidentifiedImageError, ValueError, OSError) as error:
            self.get_logger().warning(str(error), throttle_duration_sec=10.)
            return
        compressed = CompressedImage()
        compressed.header.stamp = stamp
        compressed.header.frame_id = 'b2w_front_camera_optical'
        compressed.format = 'jpeg'
        compressed.data = jpeg
        self.original.publish(compressed)
        view = Image()
        view.header = compressed.header
        view.width, view.height = rgb.size
        view.encoding = 'rgb8'
        view.step = 3 * view.width
        view.data = rgb.tobytes()
        self.preview.publish(view)
        self.frames += 1
        if self.frames == 1:
            self.get_logger().info(f'Front camera live: {full_size}, RViz {rgb.size}')


if __name__ == '__main__':
    rclpy.init()
    node = FrontCamera()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
