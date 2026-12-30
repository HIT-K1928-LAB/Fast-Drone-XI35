#!/usr/bin/env python3
"""Sample Orin host CPU and memory until the rosbag wrapper stops the sampler."""

import csv
from datetime import datetime, timezone
import json
from pathlib import Path
import signal
import statistics
import sys
import time


SAMPLE_INTERVAL_S = 1.0


def cpu_ticks():
    with open("/proc/stat", encoding="ascii") as stats:
        label, *counters = stats.readline().split()
    if label != "cpu" or len(counters) < 8:
        raise ValueError("Cannot read aggregate CPU counters from /proc/stat")
    ticks = [int(counter) for counter in counters[:8]]
    total = sum(ticks)
    return total, total - ticks[3] - ticks[4]


def memory_kib():
    values = {}
    with open("/proc/meminfo", encoding="ascii") as stats:
        for line in stats:
            field, _, value = line.partition(":")
            if field in {"MemTotal", "MemAvailable"}:
                values[field] = int(value.split()[0])
    total = values["MemTotal"]
    return total, total - values["MemAvailable"]


def sample(output):
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    stop_signals = {signal.SIGTERM}
    signal.pthread_sigmask(signal.SIG_BLOCK, stop_signals)
    stopped = False

    start = last_sample = time.monotonic()
    last_total, last_busy = cpu_ticks()
    cpu_samples = []
    ram_samples = []
    total_ticks = busy_ticks = 0
    with (output / "resource_usage.csv").open("x", newline="", encoding="utf-8") as file:
        rows = csv.writer(file)
        rows.writerow((
            "timestamp_utc", "unix_time_ns", "elapsed_s", "cpu_percent",
            "ram_used_mib", "ram_total_mib", "ram_used_percent",
        ))
        while True:
            now = time.monotonic()
            epoch_ns = time.time_ns()
            total, busy = cpu_ticks()
            total_kib, used_kib = memory_kib()
            ram_samples.append(used_kib)
            total_delta = total - last_total
            busy_delta = busy - last_busy
            cpu_percent = None
            if now - last_sample >= 0.1 and total_delta > 0 and 0 <= busy_delta <= total_delta:
                cpu_percent = 100.0 * busy_delta / total_delta
                cpu_samples.append(cpu_percent)
                total_ticks += total_delta
                busy_ticks += busy_delta
            rows.writerow((
                datetime.fromtimestamp(epoch_ns / 1e9, timezone.utc).isoformat(timespec="milliseconds"),
                epoch_ns, round(now - start, 3), "" if cpu_percent is None else round(cpu_percent, 2),
                round(used_kib / 1024, 2), round(total_kib / 1024, 2), round(100 * used_kib / total_kib, 2),
            ))
            file.flush()
            if stopped:
                break
            last_total, last_busy, last_sample = total, busy, now
            stopped = signal.sigtimedwait(stop_signals, SAMPLE_INTERVAL_S) is not None

    summary = {
        "sample_interval_s": SAMPLE_INTERVAL_S,
        "duration_s": round(now - start, 3),
        "samples": len(ram_samples),
        "cpu": {
            "valid_intervals": len(cpu_samples),
            "mean_percent": round(100 * busy_ticks / total_ticks, 2) if total_ticks else None,
            "peak_percent": round(max(cpu_samples), 2) if cpu_samples else None,
        },
        "memory": {
            "total_mib": round(total_kib / 1024, 2),
            "mean_used_mib": round(statistics.mean(ram_samples) / 1024, 2),
            "peak_used_mib": round(max(ram_samples) / 1024, 2),
            "peak_used_percent": round(100 * max(ram_samples) / total_kib, 2),
        },
    }
    with (output / "resource_summary.json").open("x", encoding="utf-8") as file:
        json.dump(summary, file, indent=2)
        file.write("\n")
    cpu = summary["cpu"]
    memory = summary["memory"]
    if cpu_samples:
        print(f"CPU 整机占用平均 {cpu['mean_percent']:.2f}%，峰值 {cpu['peak_percent']:.2f}%")
    else:
        print("CPU 采样时长不足，无法统计平均值和峰值。")
    print(
        f"内存平均 {memory['mean_used_mib']:.2f} MiB，"
        f"峰值 {memory['peak_used_mib']:.2f} MiB / {memory['total_mib']:.2f} MiB"
    )


if __name__ == "__main__":
    sample(Path(sys.argv[1]))
