#!/usr/bin/env python3
"""Create a runtime-only static target from PX4's pinned standard_vtol asset."""
import argparse
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('px4', type=Path)
    parser.add_argument('run', type=Path)
    args = parser.parse_args()
    source = args.px4 / 'Tools/simulation/gz/models/standard_vtol'
    target = args.run / 'models/target_standard_vtol'
    shutil.copytree(source, target, dirs_exist_ok=True)
    tree = ET.parse(target / 'model.sdf')
    model = tree.getroot().find('model')
    static = model.find('static')
    if static is None:
        static = ET.SubElement(model, 'static')
    static.text = 'true'
    tree.write(target / 'model.sdf', encoding='unicode')


if __name__ == '__main__':
    main()
