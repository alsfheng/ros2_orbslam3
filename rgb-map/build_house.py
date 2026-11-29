"""Add the wheelchair-sized diffbot and RGB-D sensor to AWS's Small House."""

import sys
from pathlib import Path
from xml.etree import ElementTree as ET
import yaml


def prepare_navigation(directory, source):
    params = yaml.safe_load((source / "nav2.yaml").read_text())
    amcl = params["amcl"]["ros__parameters"]
    amcl["initial_pose"].update(x=3.5, y=1.0, yaw=0.0)
    amcl["sigma_hit"] = 0.35
    for key in ("global_costmap", "local_costmap"):
        costmap = params[key][key]["ros__parameters"]
        # A circle enclosing the default chassis and tires at all headings.
        costmap["robot_radius"] = 0.52
        costmap["resolution"] = 0.05
        costmap["inflation_layer"]["inflation_radius"] = 0.65
    (directory / "house-nav2.yaml").write_text(yaml.safe_dump(params, sort_keys=False))

    rviz = yaml.safe_load((source / "house-view.rviz").read_text())
    nav = yaml.safe_load((source / "navigation.rviz").read_text())
    rviz["Panels"].extend(nav["Panels"][1:])
    view = rviz["Visualization Manager"]
    nav_view = nav["Visualization Manager"]
    view["Global Options"]["Fixed Frame"] = "map"
    view["Tools"].extend(nav_view["Tools"][2:])
    for display in nav_view["Displays"]:
        if display["Name"] in ("Surveyed office", "Planned path", "Diffbot and heading"):
            if display["Name"] == "Surveyed office":
                display["Name"] = "House occupancy map"
                display["Alpha"] = 0.5
            view["Displays"].append(display)
    view["Views"]["Saved"] = [{
        "Class": "rviz_default_plugins/TopDownOrtho",
        "Name": "House floor plan",
        "Target Frame": "<Fixed Frame>",
        "Scale": 30,
        "X": 3.5,
        "Y": 1.0,
    }]
    (directory / "house-navigation.rviz").write_text(yaml.safe_dump(rviz, sort_keys=False))


def scale_xyz(node, scale):
    values = list(map(float, node.text.split()))
    values[:3] = [value * scale for value in values[:3]]
    node.text = " ".join(f"{value:.8g}" for value in values)


def prepare_models(directory):
    models = directory / "models"
    assets = directory / "aws-assets"
    photos = assets / "photos"
    for original in (assets / "models").iterdir():
        model = original / "model.sdf"
        if not model.is_file():
            continue
        compatible = models / original.name
        compatible.mkdir(parents=True, exist_ok=True)
        for asset in original.iterdir():
            link = compatible / asset.name
            if asset.name == "meshes":
                relocated = {}
                for mesh in asset.iterdir():
                    if mesh.suffix.lower() == ".dae":
                        data = mesh.read_bytes()
                        if b"../../../../photos/" in data:
                            relocated[mesh.name] = data.replace(b"../../../../photos/", b"photos/")
                if relocated:
                    if link.is_symlink():
                        link.unlink()
                    link.mkdir(exist_ok=True)
                    for mesh in asset.iterdir():
                        destination = link / mesh.name
                        if mesh.name in relocated:
                            destination.write_bytes(relocated[mesh.name])
                        elif not destination.exists():
                            destination.symlink_to(mesh.resolve())
                    if not (link / "photos").exists():
                        (link / "photos").symlink_to(photos.resolve(), target_is_directory=True)
                    continue
            if asset.name != model.name and not link.is_symlink() and not link.exists():
                link.symlink_to(asset.resolve(), target_is_directory=asset.is_dir())
        sdf = ET.parse(model)
        # The house uses static props. Drop their legacy mass tensors, which
        # modern SDFormat validates even for stationary furniture.
        for link in sdf.iter("link"):
            inertial = link.find("inertial")
            if inertial is not None:
                link.remove(inertial)
        sdf.write(compatible / model.name, encoding="utf-8", xml_declaration=True)


def main():
    directory = Path(sys.argv[1])
    source = Path(__file__).parent
    prepare_models(directory)
    prepare_navigation(directory, source)
    sdf = ET.parse(directory / "aws-assets/worlds/small_house.world")
    sdf.getroot().set("version", "1.9")
    world = sdf.find("world")
    world.set("name", "small_house")
    world.remove(world.find("gui"))
    for pose in world.iter("pose"):
        if pose.get("frame") == "":
            pose.attrib.pop("frame")
    for filename, name in (
        ("physics", "Physics"), ("user-commands", "UserCommands"),
        ("scene-broadcaster", "SceneBroadcaster"), ("sensors", "Sensors"),
    ):
        plugin = ET.SubElement(world, "plugin", {
            "filename": f"gz-sim-{filename}-system", "name": f"gz::sim::systems::{name}",
        })
        if filename == "sensors":
            ET.SubElement(plugin, "render_engine").text = "ogre2"
    robot = ET.parse(source / "diffbot.sdf").find("model")
    scale = 2.2
    for link in robot.findall("link"):
        for selector in ("pose", "collision/pose", "visual/pose",
                         ".//box/size", ".//sphere/radius", ".//cylinder/radius", ".//cylinder/length"):
            for element in link.findall(selector):
                scale_xyz(element, scale)
        mass = link.find("inertial/mass")
        mass.text = str(float(mass.text) * scale**3)
        for inertia in link.find("inertial/inertia"):
            inertia.text = str(float(inertia.text) * scale**5)
    for selector in (".//wheel_separation", ".//wheel_radius"):
        scale_xyz(robot.find(selector), scale)
    pose = ET.Element("pose")
    pose.text = "3.5 1.0 0.025 0 0 0"
    robot.insert(0, pose)
    camera = ET.parse(source / "d435i.sdf").getroot()
    scale_xyz(camera.find("pose"), scale)
    robot.find("link[@name='base_link']").append(camera)
    world.append(robot)
    ET.indent(sdf)
    sdf.write(directory / "house.sdf", encoding="utf-8", xml_declaration=True)


if __name__ == "__main__":
    main()
