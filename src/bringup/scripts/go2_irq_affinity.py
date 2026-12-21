#!/usr/bin/env python3
"""Inspect or apply K3 Go2 control and camera interrupt placement before live navigation."""

import argparse
import json
import os
from pathlib import Path
import re
import sys

MEDIA_CPU = 2
CONTROL_CPU = 3
SYS = Path("/sys")
PROC = Path("/proc")


def _usb_actions(controller):
    """Return xHCI interrupt action names for a controller’s USB root hubs."""
    # USB 2 and USB 3 root hubs can share a single xHCI interrupt.
    return {
        f"xhci-hcd:{hub.name}"
        for hub in controller.glob("usb[0-9]*")
        if hub.is_dir() and re.fullmatch(r"usb\d+", hub.name)
    }


def _camera_actions(config):
    """Resolve a video device to the interrupt actions on its USB controller."""
    device = Path(config["camera"]["device"]).resolve(strict=True)
    if not re.fullmatch(r"video\d+", device.name):
        raise ValueError(f"Unexpected UVC device {device}")
    usb_device = (SYS / "class/video4linux" / device.name / "device").resolve(strict=True)
    for parent in usb_device.parents:
        if re.fullmatch(r"usb\d+", parent.name):
            return _usb_actions(parent.parent)
    raise ValueError(f"No USB root hub for {device}")


def _control_actions():
    """Find the USB root hub actions associated with the Go2 control interface."""
    # The accessory USB controller has a stable hardware address, unlike its bus number.
    return {
        f"xhci-hcd:{hub.name}"
        for hub in (SYS / "bus/usb/devices").glob("usb[0-9]*")
        if "c0a00000.usb2" in hub.resolve().parts
    }


def _irq_table():
    """Map Linux IRQ numbers to their current action names from sysfs."""
    table = {}
    for entry in (SYS / "kernel/irq").glob("[0-9]*/actions"):
        try:
            table[entry.parent.name] = {name.strip() for name in entry.read_text().split(",")}
        except FileNotFoundError:
            continue
    return table


def _configure_file(label, target, effective, cpu, apply):
    """Report effective CPU affinity and, when requested, apply and verify it."""
    desired = str(cpu)
    if apply and (
        target.read_text().strip() != desired or effective.read_text().strip() != desired
    ):
        target.write_text(desired + "\n")
    active = effective.read_text().strip()
    print(f"{label} active={active} target={cpu}")
    if apply and active != desired:
        raise ValueError(f"{label} effective affinity differs from CPU{cpu}")


def _configure_irq(table, names, cpu, apply):
    """Require one matching interrupt before inspecting or changing its affinity."""
    matches = [(irq, actions & names) for irq, actions in table.items() if actions & names]
    if len(matches) != 1:
        raise ValueError(f"{sorted(names)} matches {len(matches)} IRQs")
    irq, matched = matches[0]
    directory = PROC / "irq" / irq
    label = f"{','.join(sorted(matched))} IRQ{irq}"
    _configure_file(
        label, directory / "smp_affinity_list", directory / "effective_affinity_list", cpu, apply
    )


def _configure_worker(name, cpu, apply):
    """Inspect or pin a uniquely identified kernel worker to the requested CPU."""
    # Only target a unique kernel worker, never a userspace process with the same name.
    workers = []
    for task in PROC.glob("[0-9]*"):
        try:
            if (task / "comm").read_text().strip() != name:
                continue
            if re.search(r"^Kthread:\s*1$", (task / "status").read_text(), re.MULTILINE):
                workers.append(int(task.name))
        except (FileNotFoundError, ProcessLookupError):
            continue
    if len(workers) != 1:
        raise ValueError(f"{name} matches {len(workers)} kernel threads")
    tid = workers[0]
    if apply and os.sched_getaffinity(tid) != {cpu}:
        os.sched_setaffinity(tid, {cpu})
    active = os.sched_getaffinity(tid)
    print(f"{name} TID{tid} active={','.join(map(str, sorted(active)))} target={cpu}")
    if apply and active != {cpu}:
        raise ValueError(f"{name} affinity differs from CPU{cpu}")


def main():
    """Print current placement, or request pinning and report any missing driver individually."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("camera_config", type=Path)
    parser.add_argument("--apply", action="store_true", help="Write system affinity settings")
    parser.add_argument("--no-preview", action="store_true", help="Skip the GPU interrupt")
    args = parser.parse_args()
    try:
        config = json.loads(args.camera_config.read_text(encoding="utf-8"))
        if config.get("input", {}).get("type", "uvc") != "uvc":
            parser.error("Expected a live UVC camera")
        media = _camera_actions(config)
        control = _control_actions()
        if media & control:
            parser.error("Camera and Go2 control use the same xHCI controller")
    except (OSError, ValueError, KeyError, TypeError) as error:
        parser.error(str(error))

    table = _irq_table()
    irqs = [
        ({"ttyS7"}, CONTROL_CPU),
        ({"cac91000.mailbox4"}, CONTROL_CPU),
        (control, CONTROL_CPU),
        (media, MEDIA_CPU),
        ({"c0500000.linlon-v5"}, MEDIA_CPU),
        ({"v2d-irq"}, MEDIA_CPU),
    ]
    if not args.no_preview:
        irqs.append(({"pvrsrvkm"}, MEDIA_CPU))
    tty_rx = SYS / "class/tty/ttyS7/rx_cpu"
    operations = [(_configure_irq, (table, names, cpu)) for names, cpu in irqs if names]
    operations.extend(
        [
            (_configure_file, ("ttyS7 rx", tty_rx, tty_rx, CONTROL_CPU)),
            (_configure_worker, ("vq0", CONTROL_CPU)),
            (_configure_worker, ("v2d", MEDIA_CPU)),
        ]
    )
    for configure, params in operations:
        try:
            configure(*params, args.apply)
        except (OSError, ValueError) as error:
            # Drivers such as PVR can be absent before the first rendering session.
            print(f"Go2 affinity warning: {error}", file=sys.stderr)


if __name__ == "__main__":
    main()
