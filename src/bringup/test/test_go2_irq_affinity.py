"""Exercise Go2 IRQ discovery with fake sysfs paths and no changes to host affinity."""

from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

import go2_irq_affinity as affinity  # noqa: E402

def test_camera_resolves_companion_hub(tmp_path, monkeypatch):
    """The USB 3 camera on usb5 uses the interrupt registered against usb4."""
    monkeypatch.setattr(affinity, "SYS", tmp_path)
    camera = tmp_path / "video1"
    camera.touch()
    link = tmp_path / "by-id"
    link.symlink_to(camera)
    device = tmp_path / "class/video4linux/video1/device"
    device.parent.mkdir(parents=True)
    path = tmp_path / "xhci/usb5/5-1:1.0"
    path.mkdir(parents=True)
    (tmp_path / "xhci/usb4").mkdir()
    device.symlink_to(path)
    assert affinity._camera_actions({"camera": {"device": str(link)}}) == {
        "xhci-hcd:usb4", "xhci-hcd:usb5",
    }

def test_irq_dry_run_and_ambiguous_match(tmp_path, monkeypatch):
    """Ambiguous or read-only lookups must not write any IRQ."""
    monkeypatch.setattr(affinity, "PROC", tmp_path)
    directory = tmp_path / "irq/49"
    directory.mkdir(parents=True)
    target = directory / "smp_affinity_list"
    target.write_text("0-7\n")
    (directory / "effective_affinity_list").write_text("0\n")
    names = {"xhci-hcd:usb4", "xhci-hcd:usb5"}
    table = {"49": {"xhci-hcd:usb4"}}
    affinity._configure_irq(table, names, 2, False)
    with pytest.raises(ValueError, match="2 IRQs"):
        affinity._configure_irq({**table, "50": {"xhci-hcd:usb5"}}, names, 2, True)
    assert target.read_text() == "0-7\n"
    with pytest.raises(ValueError, match="effective affinity"):
        affinity._configure_irq(table, names, 2, True)
    assert target.read_text() == "2\n"
    (directory / "effective_affinity_list").write_text("2\n")
    affinity._configure_irq(table, names, 2, True)

def test_worker_requires_unique_kernel_thread(tmp_path, monkeypatch):
    """A userspace process named v2d must never be targeted by the helper."""
    monkeypatch.setattr(affinity, "PROC", tmp_path)
    masks = {77: {0, 1}, 78: {0, 1}}
    monkeypatch.setattr(affinity.os, "sched_getaffinity", masks.__getitem__)
    monkeypatch.setattr(affinity.os, "sched_setaffinity", masks.__setitem__)
    for pid in masks:
        task = tmp_path / str(pid)
        task.mkdir()
        (task / "comm").write_text("v2d\n")
        (task / "status").write_text("Kthread:\t0\n")
    with pytest.raises(ValueError, match="0 kernel"):
        affinity._configure_worker("v2d", 2, True)
    (tmp_path / "77/status").write_text("Kthread:\t1\n")
    affinity._configure_worker("v2d", 2, True)
    assert masks == {77: {2}, 78: {0, 1}}
    (tmp_path / "78/status").write_text("Kthread:\t1\n")
    with pytest.raises(ValueError, match="2 kernel"):
        affinity._configure_worker("v2d", 2, True)
