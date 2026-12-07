"""Storage management for the Pi's NVMe SSD.

Owns free-space reporting, the startup self-test, the WIPE command and --
since Dec 2026 -- the one flag every writer is gated on: storage_ok().
The CSV and video writers only create files; deletion happens here,
across all streams.

/mnt/data MUST be the NVMe SSD mounted there (docs/ssd_setup.md). If it
is not a mount point it is a plain directory on the eMMC root filesystem,
and writing there is the failure this module exists to prevent: raw video
at 12.3 MB/s fills the root filesystem in about an hour and takes the OS
down with it. So when /mnt/data is not mounted the Pi writes NOTHING --
no video, no CSV -- and keeps running, so the SPI link keeps working and
the ground learns what happened:

  - free_gb() reports 0, so the ESP raises ERR_BIT_LOW_SSD (bit 8) and,
    before LO, ERR_BIT_LOW_SSD_FOR_FLIGHT (bit 9). No new bit and no wire
    change: ssd_free_gb = 0 on a 465 GB disk is itself the tell, and the
    reason goes to stderr (the systemd journal).
  - the mount is re-checked on every refresh(), at 1 Hz, not only at
    startup: if the SSD drops while running, the directory underneath
    becomes writable again and writes would silently resume on the eMMC.
"""

import os
import shutil
import sys
from typing import Callable

BYTES_PER_GB = 1024 ** 3

# Below this, telemetry raises LOW_SSD.
LOW_SSD_GB = 20

# Below this before LO, the experiment does not have room for the full
# experiment phase (about 60 GB of raw video) plus safe margin.
LOW_SSD_FOR_FLIGHT_GB = 100


class StorageManager:

    def __init__(self, root: str,
                 mount_check: Callable[[str], bool] = os.path.ismount) -> None:
        """mount_check is os.path.ismount in flight. Tests pass a stand-in:
        a temporary directory is never a mount point."""
        self._root = root
        self._mount_check = mount_check
        self._free_bytes = 0
        self._read_failed = False
        self._mounted = False
        self._mount_reported: bool | None = None   # last state told to stderr
        self._path_ok = False
        self._writable = False
        self._space_ok = False
        self._wipe_errors = 0
        self.refresh()


    def refresh(self) -> None:
        """Re-check the mount and read free space. Called from the main
        loop at ~1 Hz, never from the poll reply path: these are
        filesystem syscalls and can block on a loaded SSD. The mount check
        is one stat() pair; cheap enough to do every time."""
        try:
            self._mounted = bool(self._mount_check(self._root))
        except OSError:
            self._mounted = False
        self._report_mount_change()

        if not self._mounted:
            # Whatever disk_usage() would say is the eMMC's free space,
            # which is exactly the wrong number to report.
            self._free_bytes = 0
            return
        try:
            self._free_bytes = shutil.disk_usage(self._root).free
            self._read_failed = False
        except OSError:
            self._read_failed = True


    def _report_mount_change(self) -> None:
        """One line to the journal per change, not one per second."""
        if self._mounted == self._mount_reported:
            return
        if self._mounted:
            if self._mount_reported is not None:
                print(f"STORAGE: {self._root} is mounted again -- writing "
                      "resumes", file=sys.stderr, flush=True)
        else:
            print(f"STORAGE: {self._root} is NOT a mount point -- the data "
                  "SSD is missing or unmounted. Refusing to write video and "
                  "CSV (they would land on the eMMC root filesystem). "
                  "Reporting 0 GB free; see docs/ssd_setup.md",
                  file=sys.stderr, flush=True)
        self._mount_reported = self._mounted


    def storage_ok(self) -> bool:
        """True only when /mnt/data is the mounted SSD. Every video and CSV
        writer is gated on this, as of the last refresh()."""
        return self._mounted


    def free_gb(self) -> int:
        """Cached free space in whole GB, rounded down, clamped to 254.
        0 whenever /mnt/data is not mounted (see the module docstring).

        This feeds a <B field in STATUS (messages.encode_status), so it
        must fit in a byte. 255 (0xFF) is reserved as the ESP32's sentinel
        for an unreachable Pi; only the ESP32 may set it, so the Pi caps
        at 254 -- which the 465 GB flight SSD does reach.
        """
        return min(254, self._free_bytes // BYTES_PER_GB)


    def self_test(self) -> bool:
        """Startup verification: mounted, writable, and enough space for
        the full experiment phase.

        Records individual failure flags rather than a single result, so
        the ground can distinguish an unmounted SSD from a full one.
        Never writes anything unless /mnt/data is the mounted SSD: the
        write test itself must not land on the eMMC.
        """
        self.refresh()
        self._path_ok = os.path.isdir(self._root) and self._mounted
        if not self._path_ok:
            self._writable = False
            self._space_ok = False
            return False

        self._writable = self._test_write()
        self.refresh()
        self._space_ok = self.free_gb() >= LOW_SSD_FOR_FLIGHT_GB

        return self._path_ok and self._writable and self._space_ok


    def _test_write(self) -> bool:
        """Actually write, sync and delete a file.

        os.access() consults permission bits, which can disagree with
        reality on a read-only mount or a full disk. The only reliable
        test is performing the operation.
        """
        path = os.path.join(self._root, ".write_test")
        try:
            with open(path, "wb") as f:
                f.write(b"\x00")
                f.flush()
                os.fsync(f.fileno())
            os.remove(path)
            return True
        except OSError:
            return False


    def wipe(self) -> int:
        """Delete stored data. Returns bytes freed.

        Deletes everything except the file currently being written in
        each directory and the uplink command log. Pre-LO imagery is
        expendable by design: the experiment data begins at SOE.

        A file still open by a writer must not be unlinked - on Linux
        that frees no space and loses the data the writer is producing.

        Refused (returns 0) when /mnt/data is not mounted: there is
        nothing of ours there to delete, and walking the eMMC deleting
        files would be a far worse fault than the one being reported.
        """
        self.refresh()
        if not self._mounted:
            return 0

        freed = 0
        for dirpath, _dirnames, filenames in os.walk(self._root):
            if not filenames:
                continue

            keep = self._newest_group(filenames)
            for name in sorted(filenames):
                if name in keep or name.startswith("uplink_commands"):
                    continue
                path = os.path.join(dirpath, name)
                try:
                    size = os.path.getsize(path)
                    os.remove(path)
                    freed += size
                except OSError:
                    self._wipe_errors += 1

        self.refresh()
        return freed


    @staticmethod
    def _newest_group(filenames: list[str]) -> set[str]:
        """The newest file, plus any sidecar sharing its stem.

        Filenames encode a zero-padded timestamp, so lexical order is
        chronological.
        """
        newest = max(filenames)
        stem = os.path.splitext(newest)[0]
        return {n for n in filenames if os.path.splitext(n)[0] == stem}
