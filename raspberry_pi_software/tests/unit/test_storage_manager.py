"""StorageManager refuses to treat an unmounted /mnt/data as storage
(IMPLEMENTATION_PLAN_2.md section 6.2, as amended).

A temporary directory is never a mount point, so every test passes its
own mount_check stand-in.
"""

from stard.storage.storage_manager import StorageManager


class Mount:
    """Switchable stand-in for os.path.ismount."""

    def __init__(self, mounted: bool) -> None:
        self.mounted = mounted
        self.calls = 0

    def __call__(self, path: str) -> bool:
        self.calls += 1
        return self.mounted


def test_unmounted_is_not_storage(tmp_path):
    sm = StorageManager(str(tmp_path), mount_check=Mount(False))
    assert sm.storage_ok() is False
    # Not the eMMC's free space: 0, so the ESP raises bits 8 and 9.
    assert sm.free_gb() == 0


def test_unmounted_self_test_fails_without_writing(tmp_path):
    sm = StorageManager(str(tmp_path), mount_check=Mount(False))
    assert sm.self_test() is False
    assert list(tmp_path.iterdir()) == []      # not even the write test


def test_unmounted_wipe_deletes_nothing(tmp_path):
    planted = tmp_path / "csv" / "sensors_TPLUS_0000001.csv"
    planted.parent.mkdir()
    planted.write_text("x")
    (tmp_path / "csv" / "sensors_TPLUS_0000002.csv").write_text("y")

    sm = StorageManager(str(tmp_path), mount_check=Mount(False))
    assert sm.wipe() == 0
    assert planted.exists()


def test_mount_is_rechecked_on_every_refresh(tmp_path):
    """Not only at startup: a mount that drops while running must stop
    writes, and one that appears late must start them."""
    mount = Mount(True)
    sm = StorageManager(str(tmp_path), mount_check=mount)
    assert sm.storage_ok() is True

    mount.mounted = False
    sm.refresh()
    assert sm.storage_ok() is False
    assert sm.free_gb() == 0

    mount.mounted = True
    sm.refresh()
    assert sm.storage_ok() is True
    assert mount.calls >= 3


def test_mounted_wipe_still_works(tmp_path):
    d = tmp_path / "csv"
    d.mkdir()
    old = d / "sensors_TPLUS_0000001.csv"
    new = d / "sensors_TPLUS_0000002.csv"
    old.write_text("old")
    new.write_text("new")

    sm = StorageManager(str(tmp_path), mount_check=Mount(True))
    assert sm.wipe() == 3
    assert not old.exists() and new.exists()


def test_mount_loss_reported_once_not_every_second(tmp_path, capsys):
    mount = Mount(False)
    sm = StorageManager(str(tmp_path), mount_check=mount)
    for _ in range(5):
        sm.refresh()
    err = capsys.readouterr().err
    assert err.count("NOT a mount point") == 1

    mount.mounted = True
    sm.refresh()
    assert "mounted again" in capsys.readouterr().err
