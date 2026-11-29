"""Insert the SDFormat-converted COOLHUT model into the house."""

import sys
from pathlib import Path
from xml.etree import ElementTree as ET

import yaml


def main():
    house, converted, output = map(Path, sys.argv[1:])
    source = Path(__file__).parent
    description = (source / "coolhut.urdf").read_text()
    urdf = ET.fromstring(description)
    (output / "coolhut-state.yaml").write_text(yaml.safe_dump({
        "robot_state_publisher": {
            "ros__parameters": {"robot_description": description, "use_sim_time": True},
        },
    }))
    robot = ET.parse(converted).find("model")
    if robot is None:
        raise ValueError("Gazebo did not convert the COOLHUT URDF to an SDF model")
    scene = ET.parse(house / "house.sdf")
    world = scene.find("world")
    old = world.find("model[@name='diffbot']")
    robot.insert(0, old.find("pose"))
    world.remove(old)

    for plugin in old.findall("plugin"):
        if plugin.get("name").endswith("DiffDrive"):
            for side in ("left", "right"):
                plugin.find(f"{side}_joint").text = f"{side}_drive_joint"
            wheel = urdf.find("link[@name='left_drive_wheel']/collision/geometry/cylinder")
            plugin.find("wheel_radius").text = wheel.attrib["radius"]
            axles = [urdf.find(f"joint[@name='{side}_drive_joint']/origin") for side in ("left", "right")]
            ys = [float(axle.attrib["xyz"].split()[1]) for axle in axles]
            plugin.find("wheel_separation").text = str(abs(ys[0] - ys[1]))
        robot.append(plugin)
    publisher = ET.SubElement(robot, "plugin", {
        "filename": "gz-sim-joint-state-publisher-system",
        "name": "gz::sim::systems::JointStatePublisher",
    })
    ET.SubElement(publisher, "topic").text = "/office_sim/joint_states"

    # Use the URDF mount for both Gazebo and ROS, including when SDFormat
    # reduces the fixed camera link into the canonical body.
    mount = urdf.find("joint[@name='d435i_mount']/origin")
    camera = ET.parse(source / "d435i.sdf").getroot()
    camera.find("pose").text = f"{mount.attrib['xyz']} {mount.attrib['rpy']}"
    robot.find("link[@name='office_base_link']").append(camera)
    world.append(robot)
    ET.indent(scene)
    scene.write(output / "coolhut-house.sdf", encoding="utf-8", xml_declaration=True)

    params = yaml.safe_load((house / "house-nav2.yaml").read_text())
    global_map = params["global_costmap"]["global_costmap"]["ros__parameters"]
    local_map = params["local_costmap"]["local_costmap"]["ros__parameters"]
    global_map["robot_radius"] = 0.34
    local_map.pop("robot_radius")
    local_map["footprint"] = "[[-0.17, -0.305], [0.79, -0.305], [0.79, 0.305], [-0.17, 0.305]]"
    local_map["footprint_padding"] = 0.015
    (output / "coolhut-nav2.yaml").write_text(yaml.safe_dump(params, sort_keys=False))

    for filename in ("house-view.rviz", "house-navigation.rviz"):
        rviz_source = source / filename if filename == "house-view.rviz" else house / filename
        rviz = yaml.safe_load(rviz_source.read_text())
        displays = rviz["Visualization Manager"]["Displays"]
        displays[:] = [display for display in displays if display["Name"] != "Diffbot and heading"]
        displays.append({
            "Class": "rviz_default_plugins/RobotModel",
            "Name": "COOLHUT wheelchair",
            "Enabled": True,
            "Description Source": "Topic",
            "Description Topic": {"Value": "/robot_description", "Durability Policy": "Transient Local"},
        })
        (output / filename).write_text(yaml.safe_dump(rviz, sort_keys=False))


if __name__ == "__main__":
    main()
