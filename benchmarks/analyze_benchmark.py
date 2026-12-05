#!/usr/bin/env python3
import os
import numpy as np
import matplotlib.pyplot as plt
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def read_target_errors(bag_path):
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=bag_path, storage_id='mcap'),
        rosbag2_py.ConverterOptions(
            input_serialization_format='cdr',
            output_serialization_format='cdr',
        ),
    )
    topic_types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    msg_type = get_message(topic_types['/f450/target_error'])

    times, err_x, areas = [], [], []
    total_frames = 0
    locked_frames = 0
    t0 = None

    while reader.has_next():
        topic, data, timestamp = reader.read_next()
        if topic != '/f450/target_error':
            continue
        msg = deserialize_message(data, msg_type)
        if t0 is None:
            t0 = timestamp
        total_frames += 1
        if msg.z > 0.0:
            locked_frames += 1
            times.append((timestamp - t0) * 1e-9)
            err_x.append(msg.x)
            areas.append(msg.z)

    lock_rate = (locked_frames / total_frames * 100.0) if total_frames > 0 else 0.0
    return np.array(times), np.array(err_x), np.array(areas), lock_rate


def compute_metrics(err_x, areas, target_area=18000.0):
    rmse_x = float(np.sqrt(np.mean(err_x ** 2)))
    peak_x = float(np.max(np.abs(err_x)))
    area_rmse = float(np.sqrt(np.mean((target_area - areas) ** 2)))
    return rmse_x, peak_x, area_rmse


def main():
    base_dir = os.path.expanduser('~/f450-yolo-tracker/benchmarks')
    p_bag = os.path.join(base_dir, 'rosbag2_p_mode')
    pid_bag = os.path.join(base_dir, 'rosbag2_pid_mode')

    t_p, ex_p, area_p, lock_p = read_target_errors(p_bag)
    t_pid, ex_pid, area_pid, lock_pid = read_target_errors(pid_bag)

    rmse_p, peak_p, armse_p = compute_metrics(ex_p, area_p)
    rmse_pid, peak_pid, armse_pid = compute_metrics(ex_pid, area_pid)

    rmse_improv = ((rmse_p - rmse_pid) / rmse_p) * 100.0 if rmse_p > 0 else 0.0
    peak_improv = ((peak_p - peak_pid) / peak_p) * 100.0 if peak_p > 0 else 0.0

    print('\n=== Benchmark Summary (Copy into README.md) ===')
    print('| Metric | P-Controller (Baseline) | PID Controller (Tuned) | Delta |')
    print('| :--- | :---: | :---: | :---: |')
    print(f'| Lateral Tracking RMSE (px) | {rmse_p:.2f} | {rmse_pid:.2f} | {rmse_improv:+.1f}% |')
    print(f'| Peak Lateral Error (px) | {peak_p:.1f} | {peak_pid:.1f} | {peak_improv:+.1f}% |')
    print(f'| Standoff Area RMSE (px²) | {armse_p:.0f} | {armse_pid:.0f} | — |')
    print(f'| Target Lock Rate (%) | {lock_p:.1f}% | {lock_pid:.1f}% | — |\n')

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 7), sharex=True)

    ax1.plot(t_p, ex_p, label=f'P-Only (RMSE: {rmse_p:.1f} px)', alpha=0.75, color='#e74c3c')
    ax1.plot(t_pid, ex_pid, label=f'PID (RMSE: {rmse_pid:.1f} px)', linewidth=1.8, color='#2980b9')
    ax1.axhline(0, color='black', linestyle='--', linewidth=0.8)
    ax1.set_ylabel('Horizontal Error (px)')
    ax1.set_title('F450 Autonomous Target Tracking: P vs. PID Controller')
    ax1.legend(loc='upper right')
    ax1.grid(True, alpha=0.3)

    ax2.plot(t_p, area_p, label='P-Only BBox Area', alpha=0.75, color='#e74c3c')
    ax2.plot(t_pid, area_pid, label='PID BBox Area', linewidth=1.8, color='#2980b9')
    ax2.axhline(18000, color='green', linestyle='--', linewidth=1.0, label='Target Standoff Area (18,000 px²)')
    ax2.set_xlabel('Time (s)')
    ax2.set_ylabel('Bounding Box Area (px²)')
    ax2.legend(loc='upper right')
    ax2.grid(True, alpha=0.3)

    plt.tight_layout()
    out_path = os.path.join(base_dir, 'p_vs_pid_comparison.png')
    plt.savefig(out_path, dpi=200)
    print(f'Saved plot to: {out_path}')
    plt.show()


if __name__ == '__main__':
    main()
