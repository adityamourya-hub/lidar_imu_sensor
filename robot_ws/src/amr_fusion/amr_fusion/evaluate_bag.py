"""evaluate_bag: score raw wheel odometry vs fused EKF output against ground truth from a rosbag2.

    ros2 run amr_fusion evaluate_bag runs/slip_01
    ros2 run amr_fusion evaluate_bag runs/slip_01 --out results/slip_01 \
        --est /wheel/odom /scan_odom /odometry/filtered --gt /ground_truth/odom

Writes:
    <out>_metrics.csv     one row per estimator
    <out>_plot.png        XY trajectories + position error over time (slip bursts shaded)
"""
import argparse
import csv
import glob
import os
import sys
from collections import defaultdict

from amr_fusion.drift_metrics import Trajectory, compare, error_series, quat_to_yaw


def _storage_id(bag_dir: str) -> str:
    if glob.glob(os.path.join(bag_dir, '*.mcap')):
        return 'mcap'          # Jazzy default
    if glob.glob(os.path.join(bag_dir, '*.db3')):
        return 'sqlite3'
    raise FileNotFoundError(f'no .mcap or .db3 files in {bag_dir}')


def read_bag(bag_dir: str, odom_topics, slip_topic='/wheel/slip_active'):
    """Return {topic: Trajectory} for Odometry topics and a list of (t, bool) for slip."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag_dir, storage_id=_storage_id(bag_dir)),
                rosbag2_py.ConverterOptions(input_serialization_format='cdr',
                                            output_serialization_format='cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = [t for t in list(odom_topics) + [slip_topic] if t in types]
    missing = [t for t in odom_topics if t not in types]
    if missing:
        print(f'warning: not in bag: {missing}', file=sys.stderr)
    reader.set_filter(rosbag2_py.StorageFilter(topics=wanted))

    cols = defaultdict(lambda: ([], [], [], []))
    slip, slip_t_receive = [], []
    while reader.has_next():
        topic, data, t_recv_ns = reader.read_next()
        msg = deserialize_message(data, get_message(types[topic]))
        if topic == slip_topic:
            slip.append(bool(msg.data))
            slip_t_receive.append(t_recv_ns * 1e-9)
            continue
        st = msg.header.stamp
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        c = cols[topic]
        c[0].append(st.sec + st.nanosec * 1e-9)
        c[1].append(p.x)
        c[2].append(p.y)
        c[3].append(quat_to_yaw(q.x, q.y, q.z, q.w))
    trajs = {k: Trajectory(*v) for k, v in cols.items() if len(v[0]) > 1}
    return trajs, list(zip(slip_t_receive, slip))


def plot(trajs, gt_topic, est_topics, slip, out_png):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    gt = trajs[gt_topic]
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 5.5))
    colors = {'/wheel/odom': '#d1495b', '/scan_odom': '#edae49', '/odometry/filtered': '#00798c'}
    first = True
    for topic in est_topics:
        if topic not in trajs:
            continue
        t, err, est_c, gt_c = error_series(trajs[topic], gt)
        if first:
            ax1.plot(gt_c.x, gt_c.y, color='black', lw=2.5, label='ground truth')
            first = False
        col = colors.get(topic)
        ax1.plot(est_c.x, est_c.y, lw=1.4, label=topic, color=col)
        ax2.plot(t, err, lw=1.4, label=topic, color=col)

    # shade slip bursts (receive-time based; good enough for a visual)
    if slip:
        t0 = gt.t[0]
        start = None
        for ts, on in slip:
            if on and start is None:
                start = ts
            elif not on and start is not None:
                ax2.axvspan(start - t0, ts - t0, color='grey', alpha=0.2, lw=0)
                start = None
        ax2.plot([], [], color='grey', alpha=0.3, lw=8, label='injected slip')

    ax1.set_aspect('equal')
    ax1.set_title('Trajectory (start-aligned)')
    ax1.set_xlabel('x [m]')
    ax1.set_ylabel('y [m]')
    ax1.legend(loc='best', fontsize=8)
    ax1.grid(alpha=0.3)
    ax2.set_title('Position error vs ground truth')
    ax2.set_xlabel('time [s]')
    ax2.set_ylabel('error [m]')
    ax2.legend(loc='upper left', fontsize=8)
    ax2.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out_png, dpi=130)
    plt.close(fig)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag', help='rosbag2 directory')
    ap.add_argument('--gt', default='/ground_truth/odom')
    ap.add_argument('--est', nargs='+', default=['/wheel/odom', '/scan_odom', '/odometry/filtered'])
    ap.add_argument('--out', default=None, help='output prefix (default: <bag>/eval)')
    args = ap.parse_args(argv)

    out = args.out or os.path.join(args.bag.rstrip('/'), 'eval')
    os.makedirs(os.path.dirname(out) or '.', exist_ok=True)

    trajs, slip = read_bag(args.bag, [args.gt] + args.est)
    if args.gt not in trajs:
        sys.exit(f'ground truth topic {args.gt} not found in bag')

    rows = []
    for topic in args.est:
        if topic in trajs:
            rows.append({'estimator': topic, **compare(trajs[topic], trajs[args.gt])})

    keys = ['estimator', 'distance_m', 'ate_rmse_m', 'final_error_m', 'max_error_m',
            'drift_pct', 'yaw_rmse_deg', 'final_yaw_error_deg']
    print(f"\n{'estimator':<22}{'dist m':>8}{'ATE m':>9}{'final m':>9}{'max m':>8}"
          f"{'drift %':>9}{'yaw rms':>9}{'yaw end':>9}")
    for r in rows:
        print(f"{r['estimator']:<22}{r['distance_m']:>8.2f}{r['ate_rmse_m']:>9.3f}{r['final_error_m']:>9.3f}"
              f"{r['max_error_m']:>8.3f}{r['drift_pct']:>9.2f}{r['yaw_rmse_deg']:>9.2f}"
              f"{r['final_yaw_error_deg']:>9.2f}")

    with open(out + '_metrics.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys, extrasaction='ignore')
        w.writeheader()
        w.writerows(rows)
    plot(trajs, args.gt, args.est, slip, out + '_plot.png')
    print(f'\nwrote {out}_metrics.csv and {out}_plot.png')


if __name__ == '__main__':
    main()
