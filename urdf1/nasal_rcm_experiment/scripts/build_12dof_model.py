#!/usr/bin/env python3
"""由原始MJCF生成tendon驱动的12输入实验模型。"""

from pathlib import Path
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT.parent / "urdf" / "mjmodel.xml"
OUTPUT = ROOT / "models" / "mjmodel_12dof.xml"
COUPLED_JOINTS = {"sg1", "sg2", "sg3", "sg4"}


def build():
    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    tree = ET.parse(SOURCE, parser=parser)
    root = tree.getroot()
    root.set("model", "nasal_robot_12dof_tendon")

    compiler = root.find("compiler")
    if compiler is None:
        compiler = ET.Element("compiler")
        root.insert(0, compiler)
    compiler.set("meshdir", "../../meshes")

    sg6_body = root.find(".//body[@name='sg6_Link']")
    if sg6_body is None:
        raise RuntimeError("原模型缺少sg6_Link")
    for site in list(sg6_body.findall("site")):
        if site.get("name") == "ee_site":
            sg6_body.remove(site)
    ET.SubElement(
        sg6_body,
        "site",
        name="ee_site",
        pos="0.010 0 0",
        size="0.0008",
        type="sphere",
        rgba="1 0.85 0 0.95",
    )

    actuator = root.find("actuator")
    if actuator is None:
        raise RuntimeError("原模型缺少actuator节点")
    for element in list(actuator):
        if element.get("joint") in COUPLED_JOINTS:
            actuator.remove(element)

    tendon = root.find("tendon")
    if tendon is None:
        tendon = ET.Element("tendon")
        root.insert(list(root).index(actuator), tendon)
    else:
        tendon.clear()

    fixed_13 = ET.SubElement(tendon, "fixed", name="tendon_sg13")
    ET.SubElement(fixed_13, "joint", joint="sg1", coef="0.5")
    ET.SubElement(fixed_13, "joint", joint="sg3", coef="0.5")
    fixed_24 = ET.SubElement(tendon, "fixed", name="tendon_sg24")
    ET.SubElement(fixed_24, "joint", joint="sg2", coef="0.5")
    ET.SubElement(fixed_24, "joint", joint="sg4", coef="0.5")

    ET.SubElement(
        actuator,
        "position",
        name="sg13_tendon",
        tendon="tendon_sg13",
        kp="2000",
        ctrllimited="true",
        ctrlrange="-0.523 0.523",
    )
    ET.SubElement(
        actuator,
        "position",
        name="sg24_tendon",
        tendon="tendon_sg24",
        kp="2000",
        ctrllimited="true",
        ctrlrange="-0.523 0.523",
    )

    equality = root.find("equality")
    if equality is None:
        equality = ET.SubElement(root, "equality")
    else:
        equality.clear()
    ET.SubElement(
        equality,
        "joint",
        name="couple_sg1_sg3",
        joint1="sg3",
        joint2="sg1",
        polycoef="0 1 0 0 0",
        solref="0.002 1",
    )
    ET.SubElement(
        equality,
        "joint",
        name="couple_sg2_sg4",
        joint1="sg4",
        joint2="sg2",
        polycoef="0 1 0 0 0",
        solref="0.002 1",
    )

    ET.indent(tree, space="  ")
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    tree.write(OUTPUT, encoding="utf-8", xml_declaration=True)
    print(f"已生成: {OUTPUT}")


if __name__ == "__main__":
    build()
