#!/usr/bin/env python3
"""
bag_to_targets.py — convert a rosbag of mirror-camera detections into a
target_logger CSV, so plot_targets can draw it.

Usage:
  ros2 run qupa_desktop bag_to_targets <bag_dir> --ns qupa_48
  ros2 run qupa_desktop bag_to_targets <bag_dir> --ns qupa_48 --plot
  ros2 run qupa_desktop bag_to_targets <bag_dir> --ns qupa_48 --yaml otra_calib.yaml

Reads <ns>/camera/detections (raw centroids) and applies the calibration in
config/vision_<ns>.yaml, so an old bag can be reprocessed after recalibrating.
If the bag only has <ns>/camera/targets, those values are used as recorded.
"""

import argparse
import csv
import math
import os
import sys

import yaml

from qupa_desktop.target_logger_node import FIELDS
from qupa_desktop.vision_geometry import MirrorModel

MAX_DISTANCE_M = 1.5    # same cut-off as target_ranger: farther → distance unknown


def default_yaml(ns):
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('qupa_desktop'), 'config',
                        f'vision_{ns}.yaml')


def open_bag(path):
    import rosbag2_py
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=''),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    return reader, types


def rows_from_bag(path, ns, model, color):
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader, types = open_bag(path)
    det_topic = f'/{ns}/camera/detections'
    tgt_topic = f'/{ns}/camera/targets'
    if det_topic in types:
        topic, raw = det_topic, True
    elif tgt_topic in types:
        topic, raw = tgt_topic, False
        print(f'el bag no tiene {det_topic}: uso {tgt_topic} tal como se grabó')
    else:
        raise SystemExit(f'el bag no tiene {det_topic} ni {tgt_topic}.\n'
                         f'tópicos en el bag: {", ".join(sorted(types)) or "ninguno"}')
    msg_type = get_message(types[topic])

    rows, t0 = [], None
    while reader.has_next():
        name, data, t_ns = reader.read_next()
        if name != topic:
            continue
        msg = deserialize_message(data, msg_type)
        t0 = t_ns if t0 is None else t0
        t = (t_ns - t0) * 1e-9
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        for tg in msg.targets:
            if color and tg.color != color:
                continue
            if raw:
                d, th, x, y, r, ok = (float(v) for v in model.project(tg.cx, tg.cy))
                ok = bool(ok)
                if not 0.0 < d <= MAX_DISTANCE_M:
                    d = x = y = float('nan')
                    ok = False
            else:
                d, th, x, y, r, ok = (tg.distance_m, tg.angle_rad, tg.x, tg.y,
                                      tg.distance_px, tg.in_range)
            rows.append([f'{t:.2f}', f'{stamp:.3f}', tg.color, f'{d:.4f}',
                         f'{math.degrees(th):.2f}', f'{x:.4f}', f'{y:.4f}',
                         f'{r:.1f}', tg.area, int(ok)])
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag', help='carpeta del rosbag (la que crea ros2 bag record)')
    ap.add_argument('--ns', required=True, help='namespace del robot observador (p.ej. qupa_48)')
    ap.add_argument('--yaml', help='calibración (default: config/vision_<ns>.yaml instalado)')
    ap.add_argument('--color', default='BLUE', help="color a convertir ('' = todos)")
    ap.add_argument('--out', help='CSV de salida (default: ~/qupa_logs/targets_<ns>_<bag>.csv)')
    ap.add_argument('--plot', action='store_true', help='generar además la gráfica')
    argv = sys.argv[1:]
    if '--ros-args' in argv:
        argv = argv[:argv.index('--ros-args')]
    args = ap.parse_args(argv)

    bag = os.path.abspath(os.path.expanduser(args.bag.rstrip('/')))
    yaml_path = os.path.expanduser(args.yaml) if args.yaml else default_yaml(args.ns)
    with open(yaml_path) as f:
        model = MirrorModel.from_params(yaml.safe_load(f)['/**']['ros__parameters'])

    rows = rows_from_bag(bag, args.ns, model, args.color.upper())
    if not rows:
        raise SystemExit(f'no hay detecciones {args.color or ""} en el bag')

    out = os.path.expanduser(args.out or os.path.join(
        '~/qupa_logs', f'targets_{args.ns}_{os.path.basename(bag)}.csv'))
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(FIELDS)
        w.writerows(rows)
    print(f'{len(rows)} filas → {out}  (calibración: {yaml_path})')

    if args.plot:
        from qupa_desktop import plot_targets
        d = plot_targets.load(out, args.color.upper())
        for line in plot_targets.summary(d, plot_targets.gaps(d['t_s'], 1.0)):
            print(line)
        plot_targets.plot(d, out, os.path.basename(out), show=False)
    return 0


if __name__ == '__main__':
    sys.exit(main())
