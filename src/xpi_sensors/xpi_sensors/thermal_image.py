"""Common outputs of the thermal cameras: a 32FC1 image in degC, the hottest and coldest pixel
and the hot spot (pixel column, row and temperature)."""
import array

from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import Image, Temperature


class ThermalPublisher:
    def __init__(self, node, frame_id):
        self.node, self.frame_id = node, frame_id
        self.image_pub = node.create_publisher(Image, '~/image', 10)
        self.max_pub = node.create_publisher(Temperature, '~/max_temperature', 10)
        self.min_pub = node.create_publisher(Temperature, '~/min_temperature', 10)
        self.hot_pub = node.create_publisher(PointStamped, '~/hotspot', 10)

    def publish(self, pixels, width, height):
        """pixels: row-major degC, ``width * height`` values."""
        stamp = self.node.get_clock().now().to_msg()
        img = Image()
        img.header.stamp, img.header.frame_id = stamp, self.frame_id
        img.height, img.width = height, width
        img.encoding = '32FC1'
        img.is_bigendian = 0
        img.step = 4 * width
        img.data = array.array('f', pixels).tobytes()
        self.image_pub.publish(img)

        hot = max(range(len(pixels)), key=pixels.__getitem__)
        for pub, value in ((self.max_pub, pixels[hot]), (self.min_pub, min(pixels))):
            t = Temperature()
            t.header.stamp, t.header.frame_id = stamp, self.frame_id
            t.temperature = float(value)
            pub.publish(t)
        p = PointStamped()
        p.header.stamp, p.header.frame_id = stamp, self.frame_id
        p.point.x, p.point.y = float(hot % width), float(hot // width)
        p.point.z = float(pixels[hot])
        self.hot_pub.publish(p)
