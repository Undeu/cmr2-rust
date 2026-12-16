#!/usr/bin/env python3
"""Download and bake public-domain celestial assets for cmr2-rust into data/.

Assets produced:
  - data/stars_bsc5.bin     : Yale Bright Star Catalog (BSC5) V <= 6.5 (STR1 binary)
  - data/moon_albedo.jpg    : NASA SVS CGI Moon Kit LROC albedo (512x256 equirectangular)
  - data/milky_way_gal.jpg  : NASA SVS Deep Star Maps 2020 Galactic diffuse map (1024x512)
"""

import argparse
import gzip
import hashlib
import io
import json
import math
import os
import struct
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DATA_DIR = ROOT / "data"
DATA_DIR.mkdir(parents=True, exist_ok=True)

# Verified SHA-256 digests of the baked celestial assets committed in data/.
EXPECTED_OUTPUT_SHA256: dict[str, str] = {
    "stars_bsc5.bin": "0aae5c74c74781867f4824657d33fb2e7da9edf5497634b74189438293fb8fd1",
    "moon_albedo.jpg": "d4f31fd122b3189493e5b6a731ab66addd1db11133fae897aaf659eb59043062",
    "milky_way_gal.jpg": "d499581d8aea9fd123d581fa8186a269476217785b1d222292aa4f2e3c2d03b2",
}

# Optional pinned SHA-256 digests for upstream source URLs (checked when present).
SOURCE_SHA256: dict[str, str] = {}


def verify_sha256(data: bytes, expected_hex: str, label: str) -> str:
    actual = hashlib.sha256(data).hexdigest().lower()
    expected = expected_hex.strip().lower()
    if actual != expected:
        raise RuntimeError(
            f"[{label}] SHA-256 mismatch: expected {expected}, got {actual}"
        )
    return actual


def verify_baked_assets(data_dir: Path = DATA_DIR) -> dict[str, str]:
    """Verify SHA-256 integrity of all baked celestial assets in data_dir."""
    verified: dict[str, str] = {}
    for filename, expected in EXPECTED_OUTPUT_SHA256.items():
        path = data_dir / filename
        if not path.is_file():
            raise RuntimeError(f"Missing celestial asset: {path}")
        digest = verify_sha256(path.read_bytes(), expected, filename)
        verified[filename] = digest
        print(f"[OK] {filename}: sha256={digest}")
    return verified


def fetch_bytes(urls: list[str], label: str, expected_sha256: str | None = None) -> bytes:
    last_err = None
    for url in urls:
        print(f"[{label}] Fetching {url} ...")
        req = urllib.request.Request(
            url,
            headers={"User-Agent": "cmr2-rust-celestial-asset-builder/1.0"},
        )
        try:
            with urllib.request.urlopen(req, timeout=60) as resp:
                data = resp.read()
                if len(data) > 1024:
                    digest = hashlib.sha256(data).hexdigest().lower()
                    pinned = expected_sha256 or SOURCE_SHA256.get(url)
                    if pinned:
                        verify_sha256(data, pinned, label)
                    print(f"[{label}] Downloaded {len(data):,} bytes (sha256={digest})")
                    return data
        except Exception as exc:
            print(f"[{label}] Failed ({exc})")
            last_err = exc
    raise RuntimeError(f"All mirrors failed for {label}: {last_err}")


def parse_hms(s: str) -> float | None:
    parts = s.strip().replace("h", " ").replace("m", " ").replace("s", " ").replace(":", " ").split()
    if len(parts) < 2:
        return None
    h = float(parts[0])
    m = float(parts[1])
    sec = float(parts[2]) if len(parts) >= 3 else 0.0
    return (h + m / 60.0 + sec / 3600.0) * 15.0


def parse_dms(s: str) -> float | None:
    s = s.strip()
    if not s:
        return None
    sign = -1.0 if s.startswith("-") or s.startswith("−") else 1.0
    s = s.lstrip("+-−")
    for ch in ("d", "°", "'", '"', "′", "″", ":"):
        s = s.replace(ch, " ")
    parts = s.split()
    if len(parts) < 2:
        return None
    d = float(parts[0])
    m = float(parts[1])
    sec = float(parts[2]) if len(parts) >= 3 else 0.0
    return sign * (d + m / 60.0 + sec / 3600.0)


def build_star_catalog() -> None:
    stars: list[tuple[float, float, float, float, str]] = []
    raw = fetch_bytes(
        [
            "https://raw.githubusercontent.com/brettonw/YaleBrightStarCatalog/master/bsc5.json",
            "https://raw.githubusercontent.com/frostoven/BSC5P-JSON-XYZ/master/bsc5p_min.json",
        ],
        "BSC5-JSON",
    )
    items = json.loads(raw.decode("utf-8"))
    for row in items:
        if not isinstance(row, dict):
            continue
        vmag_raw = row.get("Vmag") if "Vmag" in row else (row.get("V") if "V" in row else row.get("mag"))
        if vmag_raw in (None, ""):
            continue
        try:
            vmag = float(vmag_raw)
        except ValueError:
            continue
        if vmag > 6.5:
            continue
        ra_raw = row.get("RA") or row.get("ra")
        dec_raw = row.get("Dec") or row.get("dec")
        if ra_raw is None or dec_raw is None:
            continue
        ra_deg = float(ra_raw) if isinstance(ra_raw, (int, float)) else parse_hms(str(ra_raw))
        dec_deg = float(dec_raw) if isinstance(dec_raw, (int, float)) else parse_dms(str(dec_raw))
        if ra_deg is None or dec_deg is None:
            continue
        bv_raw = row.get("B-V") if "B-V" in row else row.get("bv")
        try:
            bv = float(bv_raw) if bv_raw not in (None, "") else 0.65
        except ValueError:
            bv = 0.65
        name = str(row.get("Title") or row.get("HR") or "")
        stars.append((ra_deg, dec_deg, vmag, bv, name))
    print(f"[BSC5-JSON] Parsed {len(stars)} stars with V <= 6.5")

    if len(stars) < 5000:
        raise RuntimeError(f"Too few stars parsed ({len(stars)}); aborting.")

    # Sort brightest first so truncation (if ever needed) keeps all bright stars
    stars.sort(key=lambda s: s[2])
    stars = stars[:15000]

    # Verify landmark stars
    def find_near(ra_target: float, dec_target: float, label: str) -> None:
        best = min(
            stars,
            key=lambda s: ((s[0] - ra_target) * math.cos(math.radians(dec_target))) ** 2
            + (s[1] - dec_target) ** 2,
        )
        print(
            f"  Verify {label:10s}: RA={best[0]:7.3f}° Dec={best[1]:+7.3f}° V={best[2]:+5.2f} B-V={best[3]:+5.2f} ({best[4]})"
        )

    find_near(101.287, -16.716, "Sirius")
    find_near(37.954, +89.264, "Polaris")
    find_near(88.793, +7.407, "Betelgeuse")
    find_near(78.634, -8.202, "Rigel")
    find_near(186.650, -63.099, "Acrux")

    out_path = DATA_DIR / "stars_bsc5.bin"
    with out_path.open("wb") as f:
        f.write(b"STR1")
        f.write(struct.pack("<I", len(stars)))
        for ra_deg, dec_deg, vmag, bv, _ in stars:
            ra = math.radians(ra_deg)
            dec = math.radians(dec_deg)
            x = math.cos(dec) * math.cos(ra)
            y = math.cos(dec) * math.sin(ra)
            z = math.sin(dec)
            ix = max(-32767, min(32767, int(round(x * 32767.0))))
            iy = max(-32767, min(32767, int(round(y * 32767.0))))
            iz = max(-32767, min(32767, int(round(z * 32767.0))))
            imag = max(-32767, min(32767, int(round(vmag * 100.0))))
            ibv = max(-32767, min(32767, int(round(bv * 100.0))))
            f.write(struct.pack("<hhhhhH", ix, iy, iz, imag, ibv, 0))
    print(f"[BSC5] Wrote {out_path} ({out_path.stat().st_size:,} bytes, {len(stars)} stars)")


def build_moon_albedo() -> None:
    from PIL import Image

    raw = fetch_bytes(
        [
            "https://svs.gsfc.nasa.gov/vis/a000000/a004700/a004720/lroc_color_poles_1k.tif",
            "https://svs.gsfc.nasa.gov/vis/a000000/a004700/a004720/lroc_color_poles_2k.tif",
        ],
        "NASA-Moon",
    )
    img = Image.open(io.BytesIO(raw)).convert("RGB")
    print(f"[NASA-Moon] Source size: {img.size}")
    img = img.resize((512, 256), Image.Resampling.LANCZOS)
    out_path = DATA_DIR / "moon_albedo.jpg"
    img.save(out_path, format="JPEG", quality=90, optimize=True)
    print(f"[NASA-Moon] Wrote {out_path} ({out_path.stat().st_size:,} bytes)")


def build_milky_way() -> None:
    from PIL import Image, ImageFilter

    raw = fetch_bytes(
        [
            "https://svs.gsfc.nasa.gov/vis/a000000/a004800/a004851/starmap_2020_4k_gal_print.jpg",
            "https://svs.gsfc.nasa.gov/vis/a000000/a004800/a004851/starmap_2020_8k_gal_print.jpg",
        ],
        "NASA-MilkyWay",
    )
    img = Image.open(io.BytesIO(raw)).convert("RGB")
    print(f"[NASA-MilkyWay] Source size: {img.size}")
    # Downscale to 2048x1024 first, then remove bright pinpoint stars with a 3x3 median
    # and soft blur so only the diffuse Milky Way glow, dust lanes, and Magellanic Clouds remain.
    img = img.resize((2048, 1024), Image.Resampling.LANCZOS)
    img = img.filter(ImageFilter.MedianFilter(size=3))
    img = img.filter(ImageFilter.GaussianBlur(radius=1.1))
    img = img.resize((1024, 512), Image.Resampling.LANCZOS)
    out_path = DATA_DIR / "milky_way_gal.jpg"
    img.save(out_path, format="JPEG", quality=90, optimize=True)
    print(f"[NASA-MilkyWay] Wrote {out_path} ({out_path.stat().st_size:,} bytes)")


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="Prepare or verify celestial assets in data/.")
    parser.add_argument(
        "--verify-only",
        action="store_true",
        help="Verify SHA-256 of existing baked assets in data/ without downloading.",
    )
    args = parser.parse_args(argv)
    if args.verify_only:
        verify_baked_assets()
        print("All celestial assets verified successfully.")
        return
    build_star_catalog()
    build_moon_albedo()
    build_milky_way()
    verify_baked_assets()
    print("All celestial assets prepared and verified successfully.")


if __name__ == "__main__":
    main()
