#!/usr/bin/env python3
"""Fetch the Velodyne scans of one KITTI odometry sequence from the public KITTI raw-data mirror.

Only the members that are needed (velodyne_points/data/*.bin, velodyne_points/timestamps.txt) are
extracted from the raw "sync" zip with HTTP range requests, so the camera images are never downloaded.
The ground-truth poses (data_odometry_poses.zip, 1.3 MB) and the raw calibration are fetched as well.

Usage: fetch_kitti.py --seq 04 --out <dir> [--max-frames N]
Result: <dir>/<seq>/velodyne/NNNNNN.bin, times.txt, poses.txt (cam0 frame), calib.txt (Tr velo->cam0)
"""
import argparse
import io
import os
import sys
import urllib.request
import zipfile

MIRROR = "https://s3.eu-central-1.amazonaws.com/avg-kitti/"
# KITTI odometry sequence -> (raw drive, first frame, last frame), from the odometry devkit readme
SEQUENCES = {
    "00": ("2011_10_03_drive_0027", 0, 4540),
    "01": ("2011_10_03_drive_0042", 0, 1100),
    "02": ("2011_10_03_drive_0034", 0, 4660),
    "04": ("2011_09_30_drive_0016", 0, 270),
    "05": ("2011_09_30_drive_0018", 0, 2760),
    "06": ("2011_09_30_drive_0020", 0, 1100),
    "07": ("2011_09_30_drive_0027", 0, 1100),
    "08": ("2011_09_30_drive_0028", 1100, 5170),
    "09": ("2011_09_30_drive_0033", 0, 1590),
    "10": ("2011_09_30_drive_0034", 0, 1200),
}


class HttpRangeFile(io.RawIOBase):
    """Seekable read-only file object backed by HTTP range requests."""

    def __init__(self, url):
        super().__init__()
        self.url = url
        req = urllib.request.Request(url, method="HEAD")
        with urllib.request.urlopen(req, timeout=60) as resp:  # nosec B310 - fixed https mirror
            self.size = int(resp.headers["Content-Length"])
        self.pos = 0

    def seekable(self):
        return True

    def readable(self):
        return True

    def tell(self):
        return self.pos

    def seek(self, offset, whence=io.SEEK_SET):
        if whence == io.SEEK_SET:
            self.pos = offset
        elif whence == io.SEEK_CUR:
            self.pos += offset
        else:
            self.pos = self.size + offset
        return self.pos

    def read(self, n=-1):
        if n is None or n < 0:
            n = self.size - self.pos
        n = min(n, self.size - self.pos)
        if n <= 0:
            return b""
        req = urllib.request.Request(self.url, headers={"Range": "bytes=%d-%d" % (self.pos, self.pos + n - 1)})
        with urllib.request.urlopen(req, timeout=120) as resp:  # nosec B310 - fixed https mirror
            data = resp.read()
        self.pos += len(data)
        return data

    def readinto(self, b):
        data = self.read(len(b))
        b[:len(data)] = data
        return len(data)


def download(url):
    with urllib.request.urlopen(url, timeout=120) as resp:  # nosec B310 - fixed https mirror
        return resp.read()


def read_calib(text):
    vals = {}
    for line in text.splitlines():
        if ":" in line:
            key, rest = line.split(":", 1)
            vals[key.strip()] = rest.strip()
    return vals


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seq", default="04", choices=sorted(SEQUENCES))
    ap.add_argument("--out", default=os.environ.get("FLOAM_DATA", "data"))
    ap.add_argument("--max-frames", type=int, default=0, help="only the first N frames (0 = whole sequence)")
    args = ap.parse_args()

    drive, first, last = SEQUENCES[args.seq]
    if args.max_frames > 0:
        last = min(last, first + args.max_frames - 1)
    date = drive[:10]
    out = os.path.join(args.out, args.seq)
    velo_dir = os.path.join(out, "velodyne")
    os.makedirs(velo_dir, exist_ok=True)

    # ground truth poses (cam0 frame, one 3x4 matrix per frame)
    gt_zip = zipfile.ZipFile(io.BytesIO(download(MIRROR + "data_odometry_poses.zip")))
    poses = gt_zip.read("dataset/poses/%s.txt" % args.seq).decode().splitlines()
    n = last - first + 1
    with open(os.path.join(out, "poses.txt"), "w") as f:
        f.write("\n".join(poses[:n]) + "\n")

    # calibration: Tr = R_rect_00 * [R|T]_velo_to_cam (what the odometry benchmark calls Tr)
    cal_zip = zipfile.ZipFile(io.BytesIO(download(MIRROR + "raw_data/%s_calib.zip" % date)))
    v2c = read_calib(cal_zip.read("%s/calib_velo_to_cam.txt" % date).decode())
    c2c = read_calib(cal_zip.read("%s/calib_cam_to_cam.txt" % date).decode())
    with open(os.path.join(out, "calib.txt"), "w") as f:
        f.write("R: %s\nT: %s\nR_rect_00: %s\n" % (v2c["R"], v2c["T"], c2c["R_rect_00"]))

    url = MIRROR + "raw_data/%s/%s_sync.zip" % (drive, drive)
    zf = zipfile.ZipFile(io.BufferedReader(HttpRangeFile(url), buffer_size=1 << 22))
    prefix = "%s/%s_sync/velodyne_points/" % (date, drive)
    stamps = zf.read(prefix + "timestamps.txt").decode().splitlines()[first:last + 1]
    with open(os.path.join(out, "times.txt"), "w") as f:
        f.write("\n".join(stamps) + "\n")
    total = 0
    for i, frame in enumerate(range(first, last + 1)):
        dst = os.path.join(velo_dir, "%06d.bin" % i)
        if os.path.exists(dst):
            continue
        data = zf.read(prefix + "data/%010d.bin" % frame)
        total += len(data)
        with open(dst + ".part", "wb") as f:
            f.write(data)
        os.replace(dst + ".part", dst)
        if i % 50 == 0:
            print("[fetch] seq %s frame %d/%d (%.0f MB so far)" % (args.seq, i, n, total / 1e6), flush=True)
    print("[fetch] seq %s: %d scans in %s" % (args.seq, n, velo_dir), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
