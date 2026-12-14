"""Clean the shared memory that earlier launches left in /dev/shm.

A ROS program that is killed leaves its Fast DDS segments there: about 15 MB per launch, and a
Docker container has 64 MB unless it is started with --ipc=host or --shm-size. Once it is full:
  * ROS silently falls back to UDP: slower, and the large camera images lose packets;
  * the files created in that moment are truncated, and every later node waits for them for ever
    (the launch that "freezes at the start"). `fastdds shm clean` does not remove those.
Only files that no running process has open or mapped are removed.
"""

import glob
import os
import shutil
import time

FOLDER = "/dev/shm"


def used_inodes():
    """Inodes of the /dev/shm files in use. Inodes, because a mapped semaphore appears in
    /proc/<pid>/maps under the temporary name it was created with."""
    device = os.stat(FOLDER).st_dev
    used = set()
    for proc in glob.glob("/proc/[0-9]*"):
        try:
            with open(proc + "/maps") as f:
                used.update(int(line.split()[4]) for line in f if FOLDER + "/" in line)
        except OSError:
            pass
        for fd in glob.glob(proc + "/fd/*"):
            try:
                info = os.stat(fd)
            except OSError:
                continue
            if info.st_dev == device:
                used.add(info.st_ino)
    return used


def clean(min_age=3.0):
    """Returns (files removed, bytes free, bytes in total)."""
    used, removed = used_inodes(), 0
    for path in glob.glob(FOLDER + "/fastrtps_*") + glob.glob(FOLDER + "/sem.fastrtps_*"):
        try:
            info = os.stat(path)
            if info.st_ino not in used and time.time() - info.st_mtime > min_age:
                os.unlink(path)
                removed += 1
        except OSError:
            pass  # gone in the meantime, or somebody else's
    total, _, free = shutil.disk_usage(FOLDER)
    return removed, free, total
