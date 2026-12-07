# Data SSD setup (one time, by hand)

The flight software writes all video and CSV to `/mnt/data`, and `/mnt/data` must be the 465.8 GB NVMe SSD. If it is just a directory on the eMMC root filesystem, raw video at 12.3 MB/s fills it in about an hour, and that takes the OS down with it.

These steps are **destructive**: they erase the SSD. That is why they are a procedure for a person to follow, not code that runs at boot.

```bash
# 1. Confirm the device. Expect ~465.8G, no partitions.
lsblk

# 2. Partition (assuming /dev/nvme0n1 -- CONFIRM against lsblk first).
sudo parted /dev/nvme0n1 --script mklabel gpt
sudo parted /dev/nvme0n1 --script mkpart primary ext4 0% 100%

# 3. Format. -m 0 keeps no root-reserved blocks: this filesystem holds
#    nothing but experiment data, and 5% of 465 GB is 23 GB wasted.
sudo mkfs.ext4 -m 0 -L STARDDATA /dev/nvme0n1p1

# 4. Mount it where the software expects.
sudo mkdir -p /mnt/data
sudo mount /dev/nvme0n1p1 /mnt/data
sudo chown -R star-d-pi:star-d-pi /mnt/data

# 5. Make it permanent. Mount BY LABEL, not by device node: NVMe
#    enumeration order is not guaranteed across boots.
echo 'LABEL=STARDDATA /mnt/data ext4 defaults,noatime,nofail,x-systemd.device-timeout=30 0 2' \
  | sudo tee -a /etc/fstab

# 6. Verify before rebooting, then reboot and verify again.
sudo systemctl daemon-reload
sudo mount -a
df -h /mnt/data        # must show ~458G available on /dev/nvme0n1p1
```

Why the mount options:
- `noatime`: without it, every video read updates an inode timestamp.
- `nofail`: the Pi keeps booting if the SSD is absent. That is what we want: the flight software can then report the fault over telemetry, instead of the Pi never coming up at all.

## Acceptance

```bash
df -h /mnt/data              # /dev/nvme0n1p1, ~458G
findmnt /mnt/data            # confirms it is a real mount
```

Reboot twice and confirm it mounts both times. Then run the flight software and check that `ssd_free_gb` in the telemetry reports the SSD's free space, not the eMMC's. The field is capped at 254, so a healthy, nearly empty SSD reads 254.

## What the software does when the SSD is not mounted

`storage_manager.py` checks `os.path.ismount("/mnt/data")` at startup and then once a second. While `/mnt/data` is not a mount point:

- It writes **nothing**: no video, no CSV of any kind, not even the self-test file. Anything written there would land on the eMMC.
- It keeps running and keeps servicing the SPI link, so the ground can still learn what happened.
- It reports `ssd_free_gb = 0`. The ESP then raises `LOW_SSD` (bit 8) and, before LO, `LOW_SSD_FOR_FLIGHT` (bit 9). On a healthy 465 GB SSD, a reading of exactly 0 means "not mounted".
- It prints the reason to the journal once (`journalctl -u stard.service`), and prints again when the mount comes back.
- It refuses a WIPE.

If the mount drops while the software is running, writing stops within a second. If the mount comes back, writing resumes into new files.
