#!/usr/bin/env python3
"""Download and prepare TUM RGB-D sequences into the project's data/ folder.

Usage:
    python tools/download_data.py                          # default sequences
    python tools/download_data.py freiburg1_desk freiburg3_long_office_household
    python tools/download_data.py freiburg1_xyz --data-dir D:/datasets

Needs only the Python 3.9+ standard library.

After extraction the script associates RGB and depth frames by timestamp and
rewrites rgb.txt / depth.txt so both lists have the same length and matching
indices. VirtualSensor.h requires this. The original lists are kept as
rgb_raw.txt and depth_raw.txt.

Run `python -m pip install --upgrade certifi` to ensure the CA certificates are up to date, otherwise downloads may fail.
"""

import argparse
import certifi
import sys
import tarfile
import urllib.error
import urllib.request
from pathlib import Path

# Tried in order; the second is the older address of the same dataset.
BASE_URLS = [
    "https://cvg.cit.tum.de/rgbd/dataset",
    "https://vision.in.tum.de/rgbd/dataset",
]

DEFAULT_SEQUENCES = ["freiburg1_xyz", ] #"freiburg1_desk" later

# Maximum timestamp difference (seconds) for pairing an RGB and a depth frame.
ASSOC_MAX_DIFF = 0.02


def parse_sequence(name):
    """'freiburg1_xyz' or 'rgbd_dataset_freiburg1_xyz' -> (group, folder name)."""
    name = name.removeprefix("rgbd_dataset_")
    group = name.split("_", 1)[0]
    if not group.startswith("freiburg") or "_" not in name:
        raise ValueError(f"Unrecognized sequence name '{name}' (expected e.g. freiburg1_xyz)")
    return group, f"rgbd_dataset_{name}"


def download(url, dest):
    tmp = dest.with_name(dest.name + ".part")

    def progress(blocks, block_size, total):
        if total > 0:
            done = min(blocks * block_size, total)
            sys.stdout.write(f"\r  {done / 1e6:8.1f} / {total / 1e6:.1f} MB ({100 * done / total:5.1f}%)")
            sys.stdout.flush()

    try:
        context = urllib.request.ssl.create_default_context(cafile=certifi.where())
        with urllib.request.urlopen(url, context=context) as response:
            with open(tmp, "wb") as f:
                f.write(response.read())
    finally:
        sys.stdout.write("\n")
    tmp.replace(dest)


def safe_extract(archive, dest_dir):
    dest_dir = dest_dir.resolve()
    with tarfile.open(archive, "r:gz") as tar:
        for member in tar.getmembers():
            target = (dest_dir / member.name).resolve()
            if not target.is_relative_to(dest_dir):
                raise RuntimeError(f"Unsafe path in archive: {member.name}")
        tar.extractall(dest_dir)


def read_list(path):
    """Returns (header_lines, [(timestamp_float, timestamp_str, filename), ...])."""
    header, entries = [], []
    for line in path.read_text().splitlines():
        if line.startswith("#"):
            header.append(line)
            continue
        parts = line.split()
        if len(parts) >= 2:
            entries.append((float(parts[0]), parts[0], parts[1]))
    return header, entries


def write_list(path, header, entries):
    # VirtualSensor skips exactly three header lines.
    header = (header + ["#"] * 3)[:3]
    lines = header + [f"{ts_str} {name}" for _, ts_str, name in entries]
    path.write_text("\n".join(lines) + "\n")


def associate(depth, rgb, max_diff):
    """Greedy one-to-one matching by smallest timestamp difference."""
    candidates = sorted(
        (abs(td - tr), i, j)
        for i, (td, _, _) in enumerate(depth)
        for j, (tr, _, _) in enumerate(rgb)
        if abs(td - tr) < max_diff
    )
    used_d, used_r, pairs = set(), set(), []
    for _, i, j in candidates:
        if i in used_d or j in used_r:
            continue
        used_d.add(i)
        used_r.add(j)
        pairs.append((i, j))
    pairs.sort()
    return pairs


def prepare_sequence(seq_dir):
    rgb_txt, depth_txt = seq_dir / "rgb.txt", seq_dir / "depth.txt"
    rgb_raw, depth_raw = seq_dir / "rgb_raw.txt", seq_dir / "depth_raw.txt"

    if rgb_raw.exists() and depth_raw.exists():
        print("  Frame lists already associated, skipping.")
        return

    rgb_header, rgb = read_list(rgb_txt)
    depth_header, depth = read_list(depth_txt)

    rgb_txt.replace(rgb_raw)
    depth_txt.replace(depth_raw)

    pairs = associate(depth, rgb, ASSOC_MAX_DIFF)
    write_list(depth_txt, depth_header, [depth[i] for i, _ in pairs])
    write_list(rgb_txt, rgb_header, [rgb[j] for _, j in pairs])
    print(f"  Associated {len(pairs)} frame pairs (from {len(rgb)} rgb / {len(depth)} depth images).")


def fetch_sequence(name, data_dir, keep_archive, do_associate):
    group, folder = parse_sequence(name)
    seq_dir = data_dir / folder
    print(f"[{folder}]")

    if seq_dir.is_dir():
        print("  Already extracted, skipping download.")
    else:
        archive = data_dir / f"{folder}.tgz"
        if not archive.exists():
            last_error = None
            for base in BASE_URLS:
                url = f"{base}/{group}/{folder}.tgz"
                print(f"  Downloading {url}")
                try:
                    download(url, archive)
                    break
                except (urllib.error.URLError, OSError) as e:
                    last_error = e
                    print(f"  Failed: {e}")
            else:
                raise RuntimeError(f"Could not download {folder}: {last_error}")
        print("  Extracting...")
        safe_extract(archive, data_dir)
        if not keep_archive:
            archive.unlink()

    if do_associate:
        prepare_sequence(seq_dir)
    print(f"  Ready: {seq_dir}")


def main():
    default_dir = Path(__file__).resolve().parent.parent / "data"

    parser = argparse.ArgumentParser(description="Download TUM RGB-D sequences.")
    parser.add_argument("sequences", nargs="*", default=DEFAULT_SEQUENCES,
                        help="sequence names, e.g. freiburg1_desk (default: %(default)s)")
    parser.add_argument("--data-dir", type=Path, default=default_dir,
                        help="output folder (default: %(default)s)")
    parser.add_argument("--keep-archives", action="store_true", help="keep the .tgz files")
    parser.add_argument("--no-associate", action="store_true",
                        help="do not rewrite rgb.txt/depth.txt")
    args = parser.parse_args()

    args.data_dir.mkdir(parents=True, exist_ok=True)

    failed = []
    for name in args.sequences:
        try:
            fetch_sequence(name, args.data_dir, args.keep_archives, not args.no_associate)
        except Exception as e:
            print(f"  ERROR: {e}")
            failed.append(name)

    if failed:
        print("Failed: " + ", ".join(failed))
        sys.exit(1)


if __name__ == "__main__":
    main()