"""Publish RViz visuals for the simulated office and the localized diffbot."""

import math
import sys
from pathlib import Path
from xml.etree import ElementTree as ET

import rclpy
from geometry_msgs.msg import Point, Quaternion
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray


def orientation(roll, pitch, yaw):
    sr, sp, sy = (math.sin(angle / 2) for angle in (roll, pitch, yaw))
    cr, cp, cy = (math.cos(angle / 2) for angle in (roll, pitch, yaw))
    return Quaternion(
        x=sr * cp * cy - cr * sp * sy,
        y=cr * sp * cy + sr * cp * sy,
        z=cr * cp * sy - sr * sp * cy,
        w=cr * cp * cy + sr * sp * sy,
    )


def room_marker(world):
    visual = world.find(".//model[@name='office_scan']/link/visual")
    marker = Marker()
    marker.header.frame_id = "map"
    marker.ns = "office"
    marker.type = Marker.MESH_RESOURCE
    marker.mesh_resource = visual.findtext("geometry/mesh/uri")
    marker.mesh_use_embedded_materials = True
    x, y, z, roll, pitch, yaw = map(float, visual.findtext("pose", "0 0 0 0 0 0").split())
    marker.pose.position = Point(x=x, y=y, z=z)
    marker.pose.orientation = orientation(roll, pitch, yaw)
    marker.scale.x = marker.scale.y = marker.scale.z = 1.0
    return marker


def robot_markers(world):
    model = world.find(".//model[@name='diffbot']")
    markers = []
    for link in model.findall("link"):
        x, y, z, roll, pitch, yaw = map(float, link.findtext("pose").split())
        visual = link.find("visual")
        color = list(map(float, visual.findtext("material/diffuse").split()))
        marker = Marker()
        marker.header.frame_id = "office_base_link"
        marker.ns = "diffbot"
        marker.id = len(markers)
        marker.frame_locked = True
        marker.pose.position = Point(x=x, y=y, z=z)
        marker.pose.orientation = orientation(roll, pitch, yaw)
        marker.color = ColorRGBA(r=color[0], g=color[1], b=color[2], a=color[3])
        geometry = visual.find("geometry")
        if geometry.find("box") is not None:
            marker.type = Marker.CUBE
            marker.scale.x, marker.scale.y, marker.scale.z = map(float, geometry.findtext("box/size").split())
        else:
            marker.type = Marker.CYLINDER
            marker.scale.x = marker.scale.y = 2 * float(geometry.findtext("cylinder/radius"))
            marker.scale.z = float(geometry.findtext("cylinder/length"))
        markers.append(marker)

    arrow = Marker()
    arrow.header.frame_id = "office_base_link"
    arrow.ns = "heading"
    arrow.frame_locked = True
    arrow.type = Marker.ARROW
    arrow.pose.orientation.w = 1.0
    body = markers[0]
    height = body.pose.position.z + body.scale.z / 2 + 0.085
    arrow.points = [Point(z=height), Point(x=body.scale.x + 0.24, z=height)]
    arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.055, 0.14, 0.16
    arrow.color = ColorRGBA(r=1.0, g=0.65, b=0.05, a=1.0)
    return MarkerArray(markers=[*markers, arrow])


def main():
    world = ET.parse(Path(sys.argv[1])).getroot()
    rclpy.init(args=[])
    node = rclpy.create_node("office_navigation_visuals")
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    room = node.create_publisher(Marker, "/office_sim/visuals/room", latched)
    robot = node.create_publisher(MarkerArray, "/office_sim/visuals/robot", latched)
    try:
        if world.find(".//model[@name='office_scan']") is not None:
            room.publish(room_marker(world))
        if world.find(".//model[@name='diffbot']") is not None:
            robot.publish(robot_markers(world))
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
