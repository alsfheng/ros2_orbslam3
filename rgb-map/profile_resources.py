"""Sample Linux host resources and the simulator's process tree at 1 Hz."""

import argparse
import csv
import os
import shutil
import signal
import subprocess
import time
from collections import defaultdict
from contextlib import ExitStack
from datetime import datetime
from pathlib import Path
from threading import Event
from typing import NamedTuple


MIB = 1024 ** 2
TICKS = os.sysconf("SC_CLK_TCK")
PAGE_MIB = os.sysconf("SC_PAGE_SIZE") / MIB
PROC = Path("/proc")
NVIDIA_SMI = shutil.which("nvidia-smi")


class Process(NamedTuple):
    name: str
    parent: int
    ticks: int
    threads: int
    started: int
    rss_mib: float


def read(path):
    try:
        return Path(path).read_text(errors="replace")
    except OSError:
        return ""


def values(path):
    result = {}
    for line in read(path).splitlines():
        key, _, fields = line.partition(":")
        number = fields.split()
        if number and number[0].isdigit():
            result[key] = int(number[0])
    return result


def cpu_times():
    cpus = {}
    for line in read(PROC / "stat").splitlines():
        name, *times = line.split()
        if not name.startswith("cpu"):
            break
        counts = list(map(int, times[:8]))
        cpus[name] = sum(counts), counts[3] + counts[4], counts[4]
    return cpus


def cpu_percent(before, after):
    total, idle, waiting = (new - old for old, new in zip(before, after))
    if total <= 0:
        return 0.0, 0.0
    return 100 * (total - idle) / total, 100 * waiting / total


def io_counters():
    devices = {entry.parent.name for entry in Path("/sys/block").glob("*/device")}
    # /proc/diskstats counts 512-byte sectors, regardless of physical sector size.
    disks = [line.split() for line in read(PROC / "diskstats").splitlines()]
    block_read = sum(int(row[5]) * 512 for row in disks if row[2] in devices)
    block_write = sum(int(row[9]) * 512 for row in disks if row[2] in devices)
    network = {}
    for line in read(PROC / "net/dev").splitlines()[2:]:
        interface, _, counters = line.partition(":")
        fields = counters.split()
        network[interface.strip()] = int(fields[0]), int(fields[8])
    loop_rx, loop_tx = network.pop("lo", (0, 0))
    return (block_read, block_write, loop_rx, loop_tx,
            sum(rx for rx, _ in network.values()), sum(tx for _, tx in network.values()))


def process_tree(parent, profiler):
    processes = {}
    children = defaultdict(list)
    for entry in PROC.iterdir():
        if not entry.name.isdigit():
            continue
        line = read(entry / "stat")
        if not line:
            continue
        close = line.rfind(")")
        fields = line[close + 2:].split()
        pid = int(entry.name)
        proc = Process(
            line[line.index("(") + 1:close], int(fields[1]),
            int(fields[11]) + int(fields[12]), int(fields[17]),
            int(fields[19]), int(fields[21]) * PAGE_MIB,
        )
        processes[pid] = proc
        children[proc.parent].append(pid)
    result = {}
    pending = children[parent][:]
    while pending:
        pid = pending.pop()
        if pid != profiler:
            result[pid] = processes[pid]
            pending.extend(children[pid])
    return result


def process_role(pid, name):
    cmd = read(PROC / str(pid) / "cmdline").replace("\0", " ")
    if "gz sim server" in cmd:
        return "Gazebo server / RGB-D"
    if "gz sim gui" in cmd or "gz-sim-gui" in cmd:
        return "Gazebo GUI"
    if "gz sim " in cmd:
        return "Gazebo launcher"
    if name == "rviz2":
        return "RViz"
    if "/lib/nav2_" in cmd:
        return "Nav2"
    if "depthimage_to_laserscan_node" in cmd:
        return "Depth to scan"
    if "parameter_bridge" in cmd:
        return "ROS bridges"
    return "Launch and other ROS nodes"


def nvidia(*args):
    if not NVIDIA_SMI:
        return ""
    try:
        return subprocess.run(
            [NVIDIA_SMI, *args], capture_output=True, text=True, timeout=0.9, check=True
        ).stdout
    except (OSError, subprocess.SubprocessError):
        return ""


def number(value):
    try:
        return float(value)
    except ValueError:
        return None


def gpu_devices():
    keys = ["index", "name", "utilization.gpu", "utilization.memory", "memory.used",
            "memory.total", "power.draw", "temperature.gpu"]
    query = nvidia("--query-gpu=" + ",".join(keys), "--format=csv,noheader,nounits")
    for line in query.splitlines():
        gpu, name, *metrics = [field.strip() for field in line.split(",")]
        yield ("nvidia", gpu, name, *map(number, metrics))
    for busy_path in Path("/sys/class/drm").glob("card*/device/gpu_busy_percent"):
        device = busy_path.parent
        if read(device / "vendor").strip() != "0x1002":
            continue
        busy = number(read(busy_path).strip())
        if busy is not None:
            used = number(read(device / "mem_info_vram_used").strip())
            total = number(read(device / "mem_info_vram_total").strip())
            yield ("amdgpu", device.parent.name, "AMD GPU", busy, None,
                   None if used is None else used / MIB, None if total is None else total / MIB,
                   None, None)


def gpu_processes():
    columns = []
    for line in nvidia("pmon", "-s", "um", "-c", "1").splitlines():
        if line.startswith("#"):
            if line.startswith("# gpu"):
                columns = line[1:].split()
            continue
        row = dict(zip(columns, line.split()))
        if row.get("pid", "").isdigit():
            yield (int(row["pid"]), row["gpu"], row["type"], number(row.get("sm", "")),
                   number(row.get("mem", "")), number(row.get("fb", "")))


def cpu_temperature():
    probes = []
    for sensor in Path("/sys/class/hwmon").glob("hwmon*"):
        if read(sensor / "name").strip() in {"k10temp", "coretemp", "zenpower", "cpu_thermal"}:
            probes.extend(sensor.glob("temp*_input"))
    return probes


def rate(current, previous, seconds):
    return max(0, current - previous) / seconds / MIB


def summarize(directory, started, samples, host, groups, gpus, gpu_apps):
    duration = time.monotonic() - started
    tree_ram = f"{host['tree_pss_peak'] / 1024:.2f} GiB" if host["pss_samples"] else "unavailable"
    lines = [
        f"Wall time: {duration:.1f} s | {samples} samples | {os.cpu_count()} logical CPUs",
        f"Host peak CPU: {host['cpu_peak']:.1f}% across all cores; busiest core: {host['core_peak']:.1f}%",
        f"Host peak RAM used: {host['ram_peak'] / 1024:.2f} GiB; peak swap used: {host['swap_peak'] / 1024:.2f} GiB",
        f"Simulator tree: mean {host['tree_cpu_sum'] / max(samples, 1):.2f} CPU cores, "
        f"peak {host['tree_cpu_peak']:.2f} cores; peak proportional RAM {tree_ram}",
        f"Host peak disk: {host['disk_read_peak']:.2f} MiB/s read, {host['disk_write_peak']:.2f} MiB/s written",
        f"Host peak loopback: {host['loop_rx_peak']:.2f} MiB/s received, {host['loop_tx_peak']:.2f} MiB/s sent",
        "",
        "Process groups (CPU cores and proportional RAM):",
    ]
    for role, (total, peak, memory) in sorted(groups.items()):
        memory_label = f"{memory:.0f} MiB" if memory > 0 else "unavailable"
        lines.append(f"  {role}: mean {total / max(samples, 1):.2f} cores, "
                     f"peak {peak:.2f} cores, peak RAM {memory_label}")
    lines.append("")
    if not gpus:
        lines.append("GPU counters unavailable from NVIDIA SMI or AMD sysfs.")
    for (backend, gpu, name), (util, memory, watts, temp) in sorted(gpus.items()):
        metrics = ", ".join(
            f"peak {label} {value:.1f}{unit}"
            for value, label, unit in [(util, "utilization", "%"), (memory, "memory", " MiB"),
                                       (watts, "power", " W"), (temp, "temperature", " °C")]
            if value is not None
        )
        lines.append(f"{name} ({backend} {gpu}): {metrics}")
    for role, memory in sorted(gpu_apps.items()):
        lines.append(f"  {role}: observed NVIDIA GPU process, peak {memory:.0f} MiB across its processes")
    lines.extend(["", "CPU cores: 1.0 means one fully busy logical CPU.",
                  "Proportional RAM apportions shared pages; unavailable process PSS is blank in processes.csv.",
                  "Host and GPU device totals include other apps. Process logs contain only the simulator tree."])
    summary = "\n".join(lines) + "\n"
    (directory / "summary.txt").write_text(summary)
    print(f"Resource profile saved to {directory}\n{summary}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("launcher_pid", type=int)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    stop = Event()
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: stop.set())

    directory = args.directory
    directory.mkdir(parents=True, exist_ok=True)
    started = time.monotonic()
    prev_time = started
    prev_boot = time.clock_gettime(time.CLOCK_BOOTTIME)
    prev_cpu, prev_io = cpu_times(), io_counters()
    prev_processes = {}
    roles = {}
    groups, host = defaultdict(lambda: [0.0, 0.0, 0.0]), defaultdict(float)
    gpus, gpu_apps = {}, defaultdict(float)
    probes = cpu_temperature()
    samples = 0
    next_sample = started + 1

    with ExitStack() as stack:
        def log(name, columns):
            file = stack.enter_context((directory / f"{name}.csv").open("w", newline="", buffering=1))
            writer = csv.writer(file)
            writer.writerow(("timestamp", "elapsed_s", *columns.split()))
            return writer

        system_log = log("system", "cpu_busy_pct cpu_iowait_pct busiest_core_pct load_1m cpu_temperature_c "
                         "ram_total_mib ram_used_mib ram_available_mib swap_used_mib "
                         "disk_read_mib_s disk_write_mib_s loopback_rx_mib_s loopback_tx_mib_s "
                         "network_rx_mib_s network_tx_mib_s tree_processes tree_threads "
                         "tree_cpu_cores tree_rss_mib tree_pss_mib tree_disk_read_mib_s tree_disk_write_mib_s")
        core_log = log("cpu-cores", "core busy_pct iowait_pct")
        process_log = log("processes", "pid role command cpu_cores threads rss_mib pss_mib disk_read_mib_s disk_write_mib_s")
        gpu_log = log("gpu", "backend gpu name utilization_pct memory_activity_pct vram_used_mib vram_total_mib power_w temperature_c")
        gpu_process_log = log("gpu-processes", "gpu pid role context sm_pct memory_activity_pct vram_mib")

        while not stop.is_set():
            if stop.wait(max(0, next_sample - time.monotonic())):
                break
            if not (PROC / str(args.launcher_pid)).exists():
                break
            now = time.monotonic()
            boot = time.clock_gettime(time.CLOCK_BOOTTIME)
            elapsed = now - started
            seconds = now - prev_time
            timestamp = datetime.now().astimezone().isoformat(timespec="milliseconds")
            stamp = timestamp, round(elapsed, 3)
            cpus, io = cpu_times(), io_counters()
            cpu, iowait = cpu_percent(prev_cpu["cpu"], cpus["cpu"])
            busiest = 0.0
            for core in (cpus.keys() & prev_cpu.keys()) - {"cpu"}:
                busy, waiting = cpu_percent(prev_cpu[core], cpus[core])
                core_log.writerow((*stamp, core, round(busy, 2), round(waiting, 2)))
                busiest = max(busiest, busy)

            tree = process_tree(args.launcher_pid, os.getpid())
            current_processes, totals = {}, defaultdict(lambda: [0.0, 0.0])
            total_cpu = total_rss = total_pss = disk_read = disk_write = threads = 0
            had_pss = False
            for pid, proc in tree.items():
                key = pid, proc.started
                if key not in roles:
                    roles[key] = process_role(pid, proc.name)
                role = roles[key]
                directory_proc = PROC / str(pid)
                io_process = values(directory_proc / "io")
                read_bytes, write_bytes = (io_process.get(name, 0) for name in ("read_bytes", "write_bytes"))
                first = (0, 0, 0) if proc.started >= prev_boot * TICKS - 1 else (proc.ticks, read_bytes, write_bytes)
                older = prev_processes.get(key, first)
                current_processes[key] = proc.ticks, read_bytes, write_bytes
                cores = max(0, proc.ticks - older[0]) / (seconds * TICKS)
                read_rate, write_rate = rate(read_bytes, older[1], seconds), rate(write_bytes, older[2], seconds)
                pss_kib = values(directory_proc / "smaps_rollup").get("Pss")
                pss = pss_kib / 1024 if pss_kib is not None else None
                had_pss |= pss is not None
                process_log.writerow((*stamp, pid, role, proc.name, round(cores, 3), proc.threads,
                                      round(proc.rss_mib, 2), None if pss is None else round(pss, 2),
                                      round(read_rate, 3), round(write_rate, 3)))
                total_cpu += cores
                total_rss += proc.rss_mib
                total_pss += pss or 0
                disk_read += read_rate
                disk_write += write_rate
                threads += proc.threads
                totals[role][0] += cores
                totals[role][1] += pss or 0

            memory = values(PROC / "meminfo")
            total_ram = memory["MemTotal"] / 1024
            available_ram = memory["MemAvailable"] / 1024
            swap = (memory["SwapTotal"] - memory["SwapFree"]) / 1024
            used_ram = total_ram - available_ram
            temperatures = [value / 1000 for path in probes
                            if (value := number(read(path).strip())) is not None]
            io_rates = [rate(a, b, seconds) for a, b in zip(io, prev_io)]
            system_log.writerow((*stamp, round(cpu, 2), round(iowait, 2), round(busiest, 2),
                                 read(PROC / "loadavg").split()[0], max(temperatures, default=None),
                                 round(total_ram, 2), round(used_ram, 2), round(available_ram, 2), round(swap, 2),
                                 *(round(value, 3) for value in io_rates),
                                 len(tree), threads, round(total_cpu, 3), round(total_rss, 2),
                                 round(total_pss, 2) if had_pss else None, round(disk_read, 3), round(disk_write, 3)))
            prev_cpu, prev_io, prev_processes, prev_time = cpus, io, current_processes, now
            prev_boot = boot
            samples += 1
            host["pss_samples"] += had_pss
            for key, value in (("cpu_peak", cpu), ("core_peak", busiest), ("ram_peak", used_ram),
                               ("swap_peak", swap), ("tree_cpu_peak", total_cpu), ("tree_pss_peak", total_pss)):
                host[key] = max(host[key], value)
            for key, value in zip(("disk_read_peak", "disk_write_peak", "loop_rx_peak", "loop_tx_peak"), io_rates):
                host[key] = max(host[key], value)
            host["tree_cpu_sum"] += total_cpu
            for role, (cores, pss) in totals.items():
                total, cpu_peak, pss_peak = groups[role]
                groups[role] = total + cores, max(cpu_peak, cores), max(pss_peak, pss)

            for backend, index, name, util, mem_util, used, capacity, watts, temp in gpu_devices():
                gpu_log.writerow((*stamp, backend, index, name, util, mem_util, used, capacity, watts, temp))
                identity = backend, index, name
                before = gpus.get(identity, (None,) * 4)
                gpus[identity] = tuple(max((val for val in pair if val is not None), default=None)
                                       for pair in zip(before, (util, used, watts, temp)))

            role_vram = defaultdict(float)
            if any(backend == "nvidia" for backend, _, _ in gpus):
                for pid, index, context, sm, mem, vram in gpu_processes():
                    if pid in tree:
                        role = roles[pid, tree[pid].started]
                        gpu_process_log.writerow((*stamp, index, pid, role, context, sm, mem, vram))
                        role_vram[role] += vram or 0
            for role, memory in role_vram.items():
                gpu_apps[role] = max(gpu_apps[role], memory)

            if samples % 5 == 0:
                print(f"Profile {elapsed:5.0f}s | host CPU {cpu:4.1f}% | "
                      f"simulator {total_cpu:.2f} CPU cores, {total_pss / 1024:.2f} GiB proportional RAM", flush=True)
            next_sample = max(next_sample + 1, time.monotonic())

    summarize(directory, started, samples, host, groups, gpus, gpu_apps)


if __name__ == "__main__":
    main()
