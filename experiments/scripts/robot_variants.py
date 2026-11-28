#!/usr/bin/env python3
"""URDF variants with lighter visual meshes, for R5 of the experiment plan.

  robot_variants.py ROBOT.urdf|ROBOT.urdf.xacro OUT_DIR --name NAME [--package PKG=DIR ...]

Writes OUT_DIR/NAME-<variant>.urdf with absolute mesh paths:
  full       the visual meshes as they are
  simple     every visual mesh X.ext replaced by X_simple.ext where it exists
  convex     by X_convex.ext, else X_simple.ext
  collision  by X_collision.ext
A variant that would replace no mesh is not written. package://PKG/PATH
resolves to DIR/PATH with --package PKG=DIR, else to PATH next to the URDF.
Prints the variants written.
"""

import argparse
import os
import subprocess
import sys
import xml.etree.ElementTree as ET

VARIANTS = {
    'full': [],
    'simple': ['_simple'],
    'convex': ['_convex', '_simple'],
    'collision': ['_collision'],
}


def resolve(filename, urdf_dir, packages):
    if filename.startswith('file://'):
        return filename[len('file://'):]
    if filename.startswith('package://'):
        package, _, path = filename[len('package://'):].partition('/')
        if package in packages:
            return os.path.join(packages[package], path)
        return os.path.join(urdf_dir, path)
    return filename if os.path.isabs(filename) else os.path.join(urdf_dir, filename)


def load(path):
    if path.endswith('.xacro'):
        xml = subprocess.run(['xacro', path], check=True, capture_output=True, text=True).stdout
        return ET.ElementTree(ET.fromstring(xml))
    return ET.parse(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('urdf')
    parser.add_argument('out')
    parser.add_argument('--name', required=True)
    parser.add_argument('--package', action='append', default=[])
    args = parser.parse_args()
    packages = dict(p.split('=', 1) for p in args.package)
    urdf_dir = os.path.dirname(os.path.abspath(args.urdf))
    os.makedirs(args.out, exist_ok=True)
    for variant, suffixes in VARIANTS.items():
        tree = load(args.urdf)
        replaced = missing = 0
        for visual in tree.getroot().iter('visual'):
            for mesh in visual.iter('mesh'):
                path = os.path.abspath(resolve(mesh.get('filename'), urdf_dir, packages))
                stem, ext = os.path.splitext(path)
                for suffix in suffixes:
                    candidate = stem + suffix + ext
                    if os.path.exists(candidate):
                        path = candidate
                        replaced += 1
                        break
                if not os.path.exists(path):
                    missing += 1
                mesh.set('filename', path)
        if suffixes and replaced == 0:
            continue
        if missing:
            print(f'{variant}: {missing} meshes missing', file=sys.stderr)
        out = os.path.join(args.out, f'{args.name}-{variant}.urdf')
        tree.write(out)
        print(f'{variant} {out} {replaced}')


if __name__ == '__main__':
    main()
