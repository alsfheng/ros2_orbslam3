#!/usr/bin/env python3
"""Build a Gazebo scene and a ROS occupancy grid from the wide office scan."""

import argparse
from pathlib import Path
from xml.etree import ElementTree as ET

import cv2
import numpy as np


RESOLUTION = 0.06
ORIGIN = np.array([-2.7, -6.1])
SIZE = np.array([200, 190])
SPAWN = np.array([3.6, -2.4])
SPAWN_YAW = np.pi / 2
ROBOT_RADIUS = 0.24


def load_scan(path):
    fields = {"float": "<f4", "uchar": "u1"}
    columns = []
    element = None
    with path.open("rb") as stream:
        for line in stream:
            parts = line.decode().split()
            if parts[:1] == ["format"] and parts[1] != "binary_little_endian":
                raise ValueError("Expected a little-endian binary PLY")
            if parts[:1] == ["element"]:
                element = parts[1]
                if element == "vertex":
                    count = int(parts[2])
            if parts[:1] == ["property"] and element == "vertex":
                columns.append((parts[2], fields[parts[1]]))
            if parts == ["end_header"]:
                break
        vertices = np.fromfile(stream, dtype=columns, count=count)
    return tuple(
        np.column_stack([vertices[name] for name in names])
        for names in (("x", "y", "z"), ("nx", "ny", "nz"), ("red", "green", "blue"))
    )


def floor_transform(points):
    # Seed the fit with the observed low plane in this recording. The other
    # prominent horizontal plane is the tabletop, about 0.7 m above it.
    normal = np.array([-0.45, -0.02, 0.89])
    normal /= np.linalg.norm(normal)
    central = (points[:, 0] > 1) & (points[:, 0] < 4.5) & (abs(points[:, 1]) < 2.4)
    for _ in range(5):
        samples = points[central & (abs(points @ normal + 1.66) < 0.14)]
        center = samples.mean(axis=0)
        shifted = samples - center
        _, basis = np.linalg.eigh(shifted.T @ shifted)
        normal = basis[:, 0] * np.sign(basis[2, 0])
    x_axis = np.array([1.0, 0.0, 0.0]) - normal * normal[0]
    x_axis /= np.linalg.norm(x_axis)
    rotation = np.column_stack((x_axis, np.cross(normal, x_axis), normal))
    return rotation, center @ normal


def height_support(points, low, high):
    height = points[:, 2]
    cell = np.floor((points[(height >= low) & (height < high), :2] - ORIGIN) / RESOLUTION).astype(int)
    in_grid = ((cell >= 0) & (cell < SIZE)).all(axis=1)
    grid = np.zeros(tuple(SIZE[::-1]), dtype=np.uint32)
    selected = cell[in_grid]
    np.add.at(grid, (selected[:, 1], selected[:, 0]), 1)
    return grid


def occupancy(points, floor_survey=None):
    floor = height_support(points, -0.09, 0.09) >= 3
    occupied = height_support(points, 0.13, 1.95) >= 5
    high_surface = height_support(points, 0.95, 2.25) >= 3
    floor = cv2.morphologyEx(floor.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    if floor_survey is not None:
        measured = height_support(floor_survey, -0.09, 0.09) >= 3
        # Connect short gaps in the denser floor observations. Cells outside
        # that support remain unknown, and projected obstacles always win.
        floor |= cv2.morphologyEx(
            measured.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8)
        )
    occupied = cv2.morphologyEx(
        occupied.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8)
    )
    _, labels, stats, _ = cv2.connectedComponentsWithStats(occupied)
    occupied = (labels > 0) & (stats[labels, cv2.CC_STAT_AREA] >= 5)
    floor = floor.astype(bool) & ~occupied
    distance = cv2.distanceTransform(floor.astype(np.uint8), cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
    sx, sy = np.floor((SPAWN - ORIGIN) / RESOLUTION).astype(int)
    if distance[sy, sx] * RESOLUTION < ROBOT_RADIUS:
        raise ValueError("The proposed robot start has inadequate observed floor clearance")
    return floor, occupied, high_surface, distance[sy, sx] * RESOLUTION


def write_map(path, floor, occupied):
    image = np.full(floor.shape, 205, dtype=np.uint8)
    image[floor] = 254
    image[occupied] = 0
    if not cv2.imwrite(str(path / "office.pgm"), image[::-1]):
        raise OSError("Could not write the occupancy map")
    (path / "office.yaml").write_text(
        f"image: office.pgm\nmode: trinary\nresolution: {RESOLUTION}\n"
        f"origin: [{ORIGIN[0]}, {ORIGIN[1]}, 0.0]\n"
        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n"
    )


def write_scan_visual(path, points, normals, colors):
    # OBJ triangles make the colored scan visible from within the simulator.
    # The physics geometry is built separately from projected obstacle cells.
    keep = np.isfinite(normals).all(axis=1) & (np.linalg.norm(normals, axis=1) > 0.5)
    keep &= (points[:, 2] > -0.12) & (points[:, 2] < 2.8)
    points, normals, colors = points[keep], normals[keep], colors[keep]
    _, indices = np.unique(np.floor(points / 0.065).astype(int), axis=0, return_index=True)
    points, normals, colors = points[indices], normals[indices], colors[indices]
    reference = np.tile([0.0, 0.0, 1.0], (len(points), 1))
    reference[abs(normals[:, 2]) > 0.85] = [0.0, 1.0, 0.0]
    tangent = np.cross(normals, reference)
    tangent /= np.linalg.norm(tangent, axis=1)[:, None]
    bitangent = np.cross(normals, tangent)
    vertices = np.stack(
        (
            points + bitangent * 0.057,
            points - bitangent * 0.028 - tangent * 0.052,
            points - bitangent * 0.028 + tangent * 0.052,
        ),
        axis=1,
    )
    palette = colors // 32
    material_id = palette @ np.array([64, 8, 1])
    with (path / "office-scan.obj").open("w") as mesh, (path / "office-scan.mtl").open("w") as mtl:
        mesh.write("mtllib office-scan.mtl\n")
        np.savetxt(mesh, vertices.reshape(-1, 3), "v %.4f %.4f %.4f")
        np.savetxt(mesh, np.repeat(normals, 3, axis=0), "vn %.4f %.4f %.4f")
        for group in np.unique(material_id):
            faces = np.flatnonzero(material_id == group)
            r, g, b = np.clip(colors[faces].mean(axis=0) / 255, 0.02, 1.0)
            mtl.write(f"newmtl color_{group}\nKa {r:.3f} {g:.3f} {b:.3f}\n")
            mtl.write(f"Kd {r:.3f} {g:.3f} {b:.3f}\nKs 0 0 0\nillum 1\n\n")
            mesh.write(f"g color_{group}\nusemtl color_{group}\n")
            for first in 3 * faces + 1:
                mesh.write(f"f {first}//{first} {first+1}//{first+1} {first+2}//{first+2}\n")


def element(parent, name, text=None, **attributes):
    result = ET.SubElement(parent, name, attributes)
    result.text = text
    return result


def box(link, kind, name, pose, size):
    shape = ET.SubElement(link, kind, {"name": name})
    element(shape, "pose", " ".join(f"{value:.4f}" for value in (*pose, 0, 0, 0)))
    geometry = element(shape, "geometry")
    element(element(geometry, "box"), "size", " ".join(f"{value:.4f}" for value in size))
    return shape


def write_world(path, occupied, high_surface, mesh_path, mesh_pose=None, rgbd=False):
    sdf = ET.Element("sdf", {"version": "1.9"})
    world = ET.SubElement(sdf, "world", {"name": "wide_office"})
    for system, plugin in (
        ("physics", "Physics"),
        ("user-commands", "UserCommands"),
        ("scene-broadcaster", "SceneBroadcaster"),
    ):
        ET.SubElement(
            world, "plugin",
            {"filename": f"gz-sim-{system}-system", "name": f"gz::sim::systems::{plugin}"},
        )
    scene = element(world, "scene")
    element(scene, "ambient", "0.78 0.78 0.78 1")
    element(scene, "background", "0.17 0.18 0.22 1")
    element(scene, "grid", "false")
    light = ET.SubElement(world, "light", {"name": "room_light", "type": "directional"})
    element(light, "direction", "-0.4 0.25 -1")
    element(light, "diffuse", "0.8 0.8 0.8 1")
    element(light, "cast_shadows", "false")

    floor_model = ET.SubElement(world, "model", {"name": "floor"})
    element(floor_model, "static", "true")
    floor_link = ET.SubElement(floor_model, "link", {"name": "floor_link"})
    box(floor_link, "collision", "floor", (3, -0.5, -0.05), (14, 14, 0.1))
    material = element(box(floor_link, "visual", "floor", (3, -0.5, -0.06), (14, 14, 0.1)), "material")
    element(material, "ambient", "0.19 0.20 0.23 1")
    element(material, "diffuse", "0.19 0.20 0.23 1")

    model = ET.SubElement(world, "model", {"name": "office_scan"})
    element(model, "static", "true")
    link = ET.SubElement(model, "link", {"name": "office"})
    scan = ET.SubElement(link, "visual", {"name": "colored_scan"})
    if mesh_pose is not None:
        element(scan, "pose", " ".join(str(value) for value in mesh_pose))
    mesh = element(element(scan, "geometry"), "mesh")
    element(mesh, "uri", mesh_path.resolve().as_uri())
    for row, hit in enumerate(occupied):
        edges = np.flatnonzero(np.diff(np.r_[False, hit, False]))
        for start, stop in edges.reshape(-1, 2):
            length = (stop - start) * RESOLUTION
            x, y = ORIGIN + np.array([(start + stop) / 2, row + 0.5]) * RESOLUTION
            height = 1.4 if high_surface[row, start:stop].any() else 0.72
            box(link, "collision", f"scan_{row}_{start}", (x, y, height / 2), (length, RESOLUTION, height))

    diffbot = ET.parse(Path(__file__).with_name("diffbot.sdf")).getroot().find("model")
    spawn = ET.Element("pose")
    spawn.text = f"{SPAWN[0]} {SPAWN[1]} 0.015 0 0 {SPAWN_YAW}"
    diffbot.insert(0, spawn)
    if rgbd:
        sensors = ET.SubElement(
            world, "plugin",
            {"filename": "gz-sim-sensors-system", "name": "gz::sim::systems::Sensors"},
        )
        element(sensors, "render_engine", "ogre2")
        camera = ET.parse(Path(__file__).with_name("d435i.sdf")).getroot()
        diffbot.find("link[@name='base_link']").append(camera)
    world.append(diffbot)
    ET.indent(sdf)
    ET.ElementTree(sdf).write(path / "office.sdf", encoding="unicode")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scan", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--textured-obj", type=Path, help="RTAB-Map mesh in the original scan frame")
    parser.add_argument("--floor-survey", type=Path, help="Denser PLY for additional floor observations")
    parser.add_argument("--rgbd", action="store_true", help="Add the simulated RGB-D camera")
    args = parser.parse_args()
    if args.textured_obj and not args.textured_obj.is_file():
        parser.error(f"Textured OBJ not found: {args.textured_obj}")
    args.output.mkdir(exist_ok=True, parents=True)
    points, normals, colors = load_scan(args.scan)
    rotation, floor_offset = floor_transform(points)
    points = points @ rotation
    points[:, 2] -= floor_offset
    floor_survey = None
    if args.floor_survey:
        survey, _, _ = load_scan(args.floor_survey)
        floor_survey = survey @ rotation
        floor_survey[:, 2] -= floor_offset
    floor, obstacle, high_surface, clearance = occupancy(points, floor_survey)
    write_map(args.output, floor, obstacle)
    mesh_path = args.textured_obj
    mesh_pose = None
    if mesh_path is None:
        write_scan_visual(args.output, points, normals @ rotation, colors)
        mesh_path = args.output / "office-scan.obj"
    else:
        # SDF uses roll, pitch, yaw. Apply the same floor alignment as the grid.
        transform = rotation.T
        roll = np.arctan2(transform[2, 1], transform[2, 2])
        pitch = np.arctan2(-transform[2, 0], np.hypot(transform[2, 1], transform[2, 2]))
        yaw = np.arctan2(transform[1, 0], transform[0, 0])
        mesh_pose = (0, 0, -floor_offset, roll, pitch, yaw)
    write_world(args.output, obstacle, high_surface, mesh_path, mesh_pose, args.rgbd)
    print(f"Spawn ({SPAWN[0]}, {SPAWN[1]}) has {clearance:.2f} m clearance.")
    print(f"Occupancy grid has {floor.sum()} observed free cells and {obstacle.sum()} occupied cells.")


if __name__ == "__main__":
    main()
