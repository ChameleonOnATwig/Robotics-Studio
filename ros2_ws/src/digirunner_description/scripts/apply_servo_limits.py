#!/usr/bin/env python3
"""Copy joint limits from servos.yaml into the SW2URDF export.

Run after every SolidWorks export and whenever limits in servos.yaml change.
Writes nothing if any joint is missing or inconsistent.
"""
import argparse
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

PKG = Path(__file__).resolve().parents[1]
DEFAULT_URDF = PKG / 'urdf' / 'generated' / 'digirunner_description.urdf'
DEFAULT_SERVOS = PKG.parent / 'digirunner_bringup' / 'config' / 'servos.yaml'
LIMIT_KEYS = ('lower', 'upper', 'effort', 'velocity')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--urdf', type=Path, default=DEFAULT_URDF)
    ap.add_argument('--servos', type=Path, default=DEFAULT_SERVOS)
    args = ap.parse_args()

    with open(args.servos) as f:
        params = yaml.safe_load(f)['servo_driver_node']['ros__parameters']
    names = params['joints']

    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    tree = ET.parse(args.urdf, parser=parser)
    joints = {j.get('name'): j for j in tree.getroot().iter('joint')}

    errors = []
    for name in names:
        cfg = params.get(name)
        joint = joints.get(name)
        if cfg is None:
            errors.append(f'{name}: in joints list but has no entry in servos.yaml')
            continue
        if joint is None:
            errors.append(f'{name}: not found in {args.urdf.name}')
            continue
        missing = [k for k in LIMIT_KEYS if k not in cfg]
        if missing:
            errors.append(f'{name}: missing {", ".join(missing)}')
            continue
        if cfg['lower'] >= cfg['upper']:
            errors.append(f'{name}: lower must be < upper')
            continue

        limit = joint.find('limit')
        if limit is None:
            limit = ET.SubElement(joint, 'limit')
        for key in LIMIT_KEYS:
            limit.set(key, str(float(cfg[key])))

        axis = joint.find('axis')
        if axis is not None and any(float(v) < 0 for v in axis.get('xyz').split()):
            print(f'warning: {name} axis is "{axis.get("xyz")}"; '
                  'flip its reference axis in SolidWorks', file=sys.stderr)
        print(f'{name}: [{cfg["lower"]}, {cfg["upper"]}] rad, '
              f'{cfg["effort"]} N·m, {cfg["velocity"]} rad/s')

    for name, joint in joints.items():
        if joint.get('type') != 'fixed' and name not in names:
            print(f'note: {name} is not a servo joint; keeping its exported limits',
                  file=sys.stderr)

    if errors:
        print('\n'.join(['ERROR, nothing written:'] + errors), file=sys.stderr)
        sys.exit(1)
    tree.write(args.urdf, encoding='utf-8', xml_declaration=True)


if __name__ == '__main__':
    main()
