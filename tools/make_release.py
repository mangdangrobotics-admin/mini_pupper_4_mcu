"""Make the two flash images for one robot model from a firmware build.

    idf.py build merge-bin -o merged.bin
    python tools/make_release.py <build folder> <sku1|sku2> [output folder]

Writes to dist/ (or the output folder):
  MPX-Dog_<SKU>_full_<date>.bin    flash at 0x0      (new robot; erases settings)
  MPX-Dog_<SKU>_update_<date>.bin  flash at 0x10000  (keeps Wi-Fi, calibration, settings)

Neither image reaches the storage partition (0x910000, /fs), so installed skills
and uploaded files survive both. See docs/FLASHING.md.
"""
import datetime
import hashlib
import json
import pathlib
import sys

APP = 0x10000          # first byte after nvs + phy_init (partitions.csv)
STORAGE = 0x910000     # user storage: never written by either image


def main() -> int:
    if len(sys.argv) not in (3, 4) or sys.argv[2].lower() not in ("sku1", "sku2"):
        print(__doc__)
        return 2
    build, sku = pathlib.Path(sys.argv[1]), sys.argv[2].upper()
    out = pathlib.Path(sys.argv[3]) if len(sys.argv) == 4 else pathlib.Path("dist")

    merged_path = build / "merged.bin"
    if not merged_path.is_file():
        print(f"{merged_path} not found: run `idf.py -B {build} merge-bin -o merged.bin` first")
        return 1
    merged = merged_path.read_bytes()
    files = json.loads((build / "flasher_args.json").read_text())["flash_files"]
    end = max(int(addr, 16) + (build / f).stat().st_size for addr, f in files.items())
    if len(merged) != end or end > STORAGE:
        print(f"merged.bin is {len(merged):#x} bytes, the build ends at {end:#x}: "
              "rebuild it with merge-bin after the last build")
        return 1
    if merged[APP] != 0xE9:
        print("no app image at 0x10000")
        return 1

    out.mkdir(parents=True, exist_ok=True)
    day = datetime.date.today().strftime("%Y%m%d")
    for kind, data in (("full", merged), ("update", merged[APP:])):
        path = out / f"MPX-Dog_{sku}_{kind}_{day}.bin"
        path.write_bytes(data)
        print(f"{path}  {len(data):#x} bytes  sha256 {hashlib.sha256(data).hexdigest()}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
