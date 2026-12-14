"""Only the files that nobody uses are removed (runs on a temporary folder)."""

import mmap
import os

from delivery_mission import shared_memory


def test_clean(tmp_path, monkeypatch):
    monkeypatch.setattr(shared_memory, "FOLDER", str(tmp_path))
    names = ["fastrtps_old", "fastrtps_port7417", "fastrtps_open", "fastrtps_mapped", "other"]
    for name in names:
        (tmp_path / name).write_bytes(b"x" * 4096)
        os.utime(tmp_path / name, (0, 0))
    (tmp_path / "fastrtps_port7417").write_bytes(b"")  # truncated
    os.utime(tmp_path / "fastrtps_port7417", (0, 0))
    (tmp_path / "fastrtps_new").write_bytes(b"x")
    kept = open(tmp_path / "fastrtps_open", "rb")
    with open(tmp_path / "fastrtps_mapped", "r+b") as f:
        mapped = mmap.mmap(f.fileno(), 0)
    assert shared_memory.clean()[0] == 2
    assert sorted(os.listdir(tmp_path)) == ["fastrtps_mapped", "fastrtps_new", "fastrtps_open", "other"]
    kept.close()
    mapped.close()
