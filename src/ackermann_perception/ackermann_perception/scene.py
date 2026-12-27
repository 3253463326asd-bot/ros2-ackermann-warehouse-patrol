"""Derive the sensor scene, TF extrinsics, and occupancy map."""
import argparse
import json
import math
from pathlib import Path
from xml.etree import ElementTree as ET

EXTRINSICS = {"lidar_link": (.30, 0., .235), "imu_link": (0., 0., .10)}


def element(parent, name, value):
    ET.SubElement(parent, name).text = str(value)


def vector(values):
    return " ".join(map(str, values))


def write_xml(tree, path):
    ET.indent(tree, space="  ")
    with path.open("xb") as stream:
        tree.write(stream, encoding="utf-8", xml_declaration=True)


def add_sensor(parent, name, frame, kind, frequency):
    sensor = ET.SubElement(parent, "sensor", name=name, type=kind)
    element(sensor, "pose", vector((*EXTRINSICS[frame], 0, 0, 0)))
    element(sensor, "always_on", "true")
    element(sensor, "update_rate", frequency)
    element(sensor, "topic", "/stage_5/" + name)
    return sensor


def add_fixture(world, entry, shape):
    model = ET.SubElement(world, "model", name=entry["name"])
    element(model, "static", "true")
    element(model, "pose", vector((*entry["center"], 0, 0, 0)))
    link = ET.SubElement(model, "link", name="body")
    for tag in ("collision", "visual"):
        child = ET.SubElement(link, tag, name=tag)
        primitive = ET.SubElement(ET.SubElement(child, "geometry"), shape)
        if shape == "box":
            element(primitive, "size", vector(entry["size"]))
        else:
            element(primitive, "radius", entry["radius"])
            element(primitive, "length", entry["height"])


def paint(visual, color):
    material = ET.SubElement(visual, "material")
    for tag in ("ambient", "diffuse"):
        element(material, tag, color)


def warehouse_floor(world, ground, layout):
    # Fortress draws its stock square grid around (0, 0). Use the actual
    # map extents for the floor and its metre marks, leaving physics alone.
    scene = world.find("scene")
    if scene is None:
        scene = ET.SubElement(world, "scene")
    grid = scene.find("grid")
    if grid is None:
        grid = ET.SubElement(scene, "grid")
    grid.text = "false"

    x0, y0 = layout["origin_m"]
    width, depth = layout["size_m"]
    cx, cy = x0 + width / 2, y0 + depth / 2
    floor = ground.find("visual[@name='surface_visual']")
    floor.find("geometry/plane/size").text = vector((width, depth))
    element(floor, "pose", vector((cx, cy, 0, 0, 0, 0)))

    # The perimeter walls bound the grid. Lines sit below the station pads.
    def stripe(name, x, y, dx, dy):
        visual = ET.SubElement(ground, "visual", name=name)
        element(visual, "pose", vector((x, y, .002, 0, 0, 0)))
        element(visual, "cast_shadows", "false")
        box = ET.SubElement(ET.SubElement(visual, "geometry"), "box")
        element(box, "size", vector((dx, dy, .001)))
        paint(visual, ".29 .34 .37 1")

    for i in range(1, math.ceil(width)):
        stripe(f"grid_x_{i}", x0 + i, cy, .035, depth)
    for i in range(1, math.ceil(depth)):
        stripe(f"grid_y_{i}", cx, y0 + i, width, .035)


def dress_warehouse(world, layout):
    ground = world.find("model[@name='ground']/link")
    ground.find("collision/geometry/plane/size").text = "48 48"
    warehouse_floor(world, ground, layout)
    for entry in layout["boxes"]:
        link = world.find(f"model[@name='{entry['name']}']/link")
        kind = entry["name"].split("_")[0]
        paint(link.find("visual"), {"rack":".13 .26 .35 1", "crate":".66 .39 .18 1",
                                    "wall":".62 .69 .71 1"}[kind])
        if kind == "rack":
            w, d, h = entry["size"]
            for level in (-.39, .39):
                beam = ET.SubElement(link, "visual", name=f"beam_{level}")
                element(beam, "pose", f"0 0 {level} 0 0 0")
                element(ET.SubElement(ET.SubElement(beam, "geometry"), "box"),
                        "size", vector((w+.006, d+.006, .068)))
                paint(beam, ".97 .48 .07 1")
    for actor in layout["actors"]:
        add_fixture(world, actor, "cylinder")
        visual = world.find(f"model[@name='{actor['name']}']/link/visual")
        paint(visual, ".89 .16 .06 1")
    for name, x, y, heading in layout["stations"]:
        pad = ET.SubElement(ground, "visual", name=f"station_{name}")
        element(pad, "pose", f"{x} {y} .006 0 0 {heading}")
        element(ET.SubElement(ET.SubElement(pad, "geometry"), "box"), "size", "1.1 .90 .009")
        paint(pad, ".06 .65 .42 1" if name != "HOME" else ".09 .37 .92 1")
        mark = ET.SubElement(ground, "visual", name=f"direction_{name}")
        element(mark, "pose", f"{x+.39*math.cos(heading)} {y+.39*math.sin(heading)} .014 0 0 {heading}")
        element(ET.SubElement(ET.SubElement(mark, "geometry"), "box"), "size", ".095 .78 .006")
        paint(mark, ".95 .97 1 1")


def derive(base_world, description, geometry_file, output, crossing):
    layout = json.loads(geometry_file.read_text(encoding="utf-8"))
    original = description / "models/inspection_vehicle"
    resources = output / "sensor_models"
    model_dir = resources / "inspection_vehicle"
    model_dir.mkdir(parents=True)
    model = ET.parse(original / "model.sdf")
    chassis = model.find("model/link[@name='base_link']")
    lidar = ET.SubElement(add_sensor(chassis, "lidar", "lidar_link", "gpu_lidar", 12), "lidar")
    horizontal = ET.SubElement(ET.SubElement(lidar, "scan"), "horizontal")
    for tag, value in (("samples", 481), ("resolution", 1),
                       ("min_angle", -math.pi), ("max_angle", math.pi)):
        element(horizontal, tag, value)
    limits = ET.SubElement(lidar, "range")
    for tag, value in (("min", .05), ("max", 8.0), ("resolution", .01)):
        element(limits, tag, value)
    add_sensor(chassis, "imu", "imu_link", "imu", 50)
    write_xml(model, model_dir / "model.sdf")
    with (model_dir / "model.config").open("xb") as file:
        file.write((original / "model.config").read_bytes())

    tree = ET.parse(base_world)
    world = tree.find("world")
    for name, plugin in (("imu", "Imu"), ("sensors", "Sensors")):
        provider = ET.SubElement(world, "plugin", filename=f"ignition-gazebo-{name}-system",
                                 name=f"ignition::gazebo::systems::{plugin}")
        if name == "sensors":
            element(provider, "render_engine", "ogre2")
    for box in layout["boxes"]:
        add_fixture(world, box, "box")
    if layout.get("actors"):
        dress_warehouse(world, layout)
    if crossing:
        add_fixture(world, layout["crossing"], "cylinder")
    scene = output / "sensor_world.sdf"
    write_xml(tree, scene)

    robot = ET.parse(description / "urdf/inspection_vehicle.urdf").getroot()
    for child, xyz in EXTRINSICS.items():
        ET.SubElement(robot, "link", name=child)
        joint = ET.SubElement(robot, "joint", name=child + "_mount", type="fixed")
        ET.SubElement(joint, "parent", link="base_link")
        ET.SubElement(joint, "child", link=child)
        ET.SubElement(joint, "origin", xyz=vector(xyz))
    return scene, resources, ET.tostring(robot, encoding="unicode")


def make_map(layout_file):
    layout = json.loads(layout_file.read_text(encoding="utf-8"))
    origin = layout["origin_m"]
    resolution = layout["resolution_m"]
    width, height = (round(size / resolution) for size in layout["size_m"])
    cells = bytearray()
    for row in range(height - 1, -1, -1):
        y = origin[1] + (row + .5) * resolution
        for col in range(width):
            x = origin[0] + (col + .5) * resolution
            occupied = any(abs(x - box["center"][0]) <= (box["size"][0] + resolution)/2
                           and abs(y - box["center"][1]) <= (box["size"][1] + resolution)/2
                           for box in layout["boxes"])
            cells.append(0 if occupied else 254)
    stem = "warehouse" if layout.get("stations") else "inspection_lab"
    with layout_file.with_name(stem + ".pgm").open("xb") as f:
        f.write(f"P5\n{width} {height}\n255\n".encode("ascii"))
        f.write(cells)
    with layout_file.with_name(stem + ".yaml").open("x", encoding="utf-8") as f:
        f.write(f"image: {stem}.pgm\nresolution: {resolution}\n"
                f"origin: [{origin[0]}, {origin[1]}, 0.0]\nnegate: 0\n"
                "occupied_thresh: 0.65\nfree_thresh: 0.196\nmode: trinary\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("layout", type=Path)
    make_map(parser.parse_args().layout)

