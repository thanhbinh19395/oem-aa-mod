#!/usr/bin/env python3
"""Pre-render transparent RGBA PNG icons for the Mazda CMU VietMap OSD overlay.

Sources:
  - Traffic sign SVGs and dark-mode lane SVGs from carplay-helper-ios's
    Shared/TrafficSignAssets.xcassets
  - Clean inline SVG templates for speed circles (ring_lim, ring_over, ring_spd)
    and Mode 5 (Ultra) navigation maneuver arrows (nav_*.png)

Rasterization uses headless Google Chrome with a transparent background
(--default-background-color=00000000) and crops/verifies true RGBA alpha=0
corners so there are never opaque boxes on the CMU overlay.
"""

from __future__ import annotations

import json
import os
import struct
import subprocess
import sys
import tempfile
import urllib.parse
import zlib
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
OUT_DIR = SCRIPT_DIR / "icons"
DEFAULT_ASSETS_DIR = Path(
    os.environ.get(
        "CPH_ASSETS_DIR",
        str(SCRIPT_DIR.parents[3] / "carplay-helper-ios" / "Shared" / "TrafficSignAssets.xcassets"),
    )
)

CHROME_CANDIDATES = [
    "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome",
    "/Applications/Chromium.app/Contents/MacOS/Chromium",
    "google-chrome",
    "chromium",
]

# Exact VietMapSignCode hex -> imageset basename mapping
SIGN_MAP = {
    "01": "sign_no_left_turn",
    "02": "sign_no_right_turn",
    "03": "sign_no_left_right_turn",
    "04": "sign_no_u_turn",
    "05": "sign_no_left_u_turn",
    "06": "sign_no_right_u_turn",
    "07": "sign_no_entry",
    "08": "sign_no_entry_no_left",
    "09": "sign_no_entry_no_right",
    "10": "sign_no_passing_start",
    "11": "sign_no_passing_end",
    "12": "sign_residential_start",
    "13": "sign_residential_end",
    "14": "sign_no_parking",
    "15": "sign_toll_station",
    "16": "sign_railway",
    "17": "sign_tunnel",
    "18": "sign_rest_area",
    "19": "sign_stop_lane",
    "1a": "sign_no_park_no_stop",
    "1b": "sign_no_parking_odd",
    "1c": "sign_no_parking_even",
    "20": "sign_speed_camera",
    "21": "sign_traffic_camera",
    "22": "sign_penalty_camera",
    "23": "sign_speed_checkpoint",
}

RING_SVGS = {
    "ring_lim": """<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 96 96" width="96" height="96">
  <circle cx="48" cy="48" r="42" fill="#FFFFFF" stroke="#E31E26" stroke-width="10"/>
</svg>""",
    "ring_over": """<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 96 96" width="96" height="96">
  <circle cx="48" cy="48" r="43" fill="#E31E26" stroke="#FFFFFF" stroke-width="6"/>
</svg>""",
    "ring_spd": """<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 96 96" width="96" height="96">
  <defs>
    <linearGradient id="g" x1="0" y1="0" x2="1" y2="1">
      <stop offset="0%" stop-color="#3B82F6"/>
      <stop offset="100%" stop-color="#22D3EE"/>
    </linearGradient>
  </defs>
  <circle cx="48" cy="48" r="43" fill="#1B2432" stroke="url(#g)" stroke-width="6"/>
</svg>""",
}

NAV_SVGS = {
    "nav_straight": """<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 72 72" width="72" height="72">
  <path d="M36 10 L54 30 H43 V62 H29 V30 H18 Z" fill="#FFFFFF"/>
</svg>""",
    "nav_left": """<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 72 72" width="72" height="72">
  <path d="M52 62 V38 C52 34 49 31 45 31 H28 V42 L10 25 L28 8 V19 H46 C57 19 64 26 64 37 V62 Z" fill="#FFFFFF"/>
</svg>""",
    "nav_right": """<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 72 72" width="72" height="72">
  <path d="M20 62 V38 C20 34 23 31 27 31 H44 V42 L62 25 L44 8 V19 H26 C15 19 8 26 8 37 V62 Z" fill="#FFFFFF"/>
</svg>""",
    "nav_slight_left": """<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 72 72" width="72" height="72">
  <path d="M46 62 V42 L26 22 L19 29 L16 10 L35 13 L28 20 L53 45 V62 Z" fill="#FFFFFF" stroke="#FFFFFF" stroke-width="3" stroke-linejoin="round"/>
</svg>""",
    "nav_slight_right": """<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 72 72" width="72" height="72">
  <path d="M26 62 V42 L46 22 L53 29 L56 10 L37 13 L44 20 L19 45 V62 Z" fill="#FFFFFF" stroke="#FFFFFF" stroke-width="3" stroke-linejoin="round"/>
</svg>""",
    "nav_sharp_left": """<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 72 72" width="72" height="72">
  <path d="M52 62 V20 C52 14 44 12 40 16 L24 34 L17 27 L14 49 L36 46 L29 39 L44 24 V62 Z" fill="#FFFFFF" stroke="#FFFFFF" stroke-width="2.5" stroke-linejoin="round"/>
</svg>""",
    "nav_sharp_right": """<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 72 72" width="72" height="72">
  <path d="M20 62 V20 C20 14 28 12 32 16 L48 34 L55 27 L58 49 L36 46 L43 39 L28 24 V62 Z" fill="#FFFFFF" stroke="#FFFFFF" stroke-width="2.5" stroke-linejoin="round"/>
</svg>""",
    "nav_uturn": """<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 72 72" width="72" height="72">
  <path d="M50 62 V28 C50 18 42 12 34 12 C25 12 18 19 18 28 V42 H8 L23 60 L38 42 H28 V28 C28 24 31 21 34 21 C38 21 40 24 40 28 V62 Z" fill="#FFFFFF"/>
</svg>""",
    "nav_roundabout": """<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 72 72" width="72" height="72">
  <circle cx="36" cy="38" r="14" fill="none" stroke="#FFFFFF" stroke-width="7"/>
  <path d="M36 52 V64" stroke="#FFFFFF" stroke-width="7" stroke-linecap="butt"/>
  <path d="M36 8 L49 22 H40 V26 H32 V22 H23 Z" fill="#FFFFFF"/>
</svg>""",
    "nav_fork_left": """<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 72 72" width="72" height="72">
  <path d="M40 62 V38 L52 24" fill="none" stroke="rgba(255,255,255,0.40)" stroke-width="8" stroke-linecap="round"/>
  <path d="M36 62 V38 L22 22" fill="none" stroke="#FFFFFF" stroke-width="8" stroke-linecap="butt"/>
  <polygon points="14,12 34,14 16,32" fill="#FFFFFF"/>
</svg>""",
    "nav_fork_right": """<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 72 72" width="72" height="72">
  <path d="M32 62 V38 L20 24" fill="none" stroke="rgba(255,255,255,0.40)" stroke-width="8" stroke-linecap="round"/>
  <path d="M36 62 V38 L50 22" fill="none" stroke="#FFFFFF" stroke-width="8" stroke-linecap="butt"/>
  <polygon points="58,12 56,32 38,14" fill="#FFFFFF"/>
</svg>""",
    "nav_dest": """<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 72 72" width="72" height="72">
  <path d="M36 8 C23 8 14 17 14 30 C14 46 36 64 36 64 C36 64 58 46 58 30 C58 17 49 8 36 8 Z" fill="#EF4444"/>
  <circle cx="36" cy="29" r="9" fill="#FFFFFF"/>
</svg>""",
}


def find_chrome() -> str:
    for cand in CHROME_CANDIDATES:
        if os.path.isabs(cand) and os.path.isfile(cand) and os.access(cand, os.X_OK):
            return cand
        for d in os.environ.get("PATH", "").split(os.pathsep):
            p = os.path.join(d, cand)
            if os.path.isfile(p) and os.access(p, os.X_OK):
                return p
    raise RuntimeError("Headless Chrome/Chromium binary not found")


def read_png_rgba_corner_and_size(png_path: Path) -> tuple[int, int, int, int]:
    """Return (width, height, color_type, corner_alpha) using stdlib only."""
    data = png_path.read_bytes()
    if data[:8] != b"\x89PNG\r\n\x1a\n":
        raise ValueError(f"Not a PNG: {png_path}")
    pos = 8
    idat = bytearray()
    width = height = bit_depth = color_type = 0
    while pos < len(data):
        length = struct.unpack(">I", data[pos : pos + 4])[0]
        ctype = data[pos + 4 : pos + 8]
        chunk = data[pos + 8 : pos + 8 + length]
        pos += 12 + length
        if ctype == b"IHDR":
            width, height, bit_depth, color_type = struct.unpack(">IIBB", chunk[:10])
            if bit_depth != 8:
                raise ValueError(f"Unsupported bit depth {bit_depth} in {png_path}")
        elif ctype == b"IDAT":
            idat.extend(chunk)
        elif ctype == b"IEND":
            break
    if color_type == 6:  # RGBA
        raw = zlib.decompress(bytes(idat))
        # Row 0: filter byte + first pixel (R,G,B,A)
        ftype = raw[0]
        if ftype in (0, 1, 2, 3, 4):
            corner_alpha = raw[4]
        else:
            corner_alpha = 255
        return width, height, color_type, corner_alpha
    return width, height, color_type, 255


def find_lane_dark_svg(imageset_dir: Path) -> Path | None:
    contents = imageset_dir / "Contents.json"
    if not contents.is_file():
        return None
    meta = json.loads(contents.read_text(encoding="utf-8"))
    dark_file = None
    fallback_file = None
    for img in meta.get("images", []):
        fn = img.get("filename")
        if not fn or not fn.endswith(".svg"):
            continue
        apps = img.get("appearances", [])
        if any(a.get("appearance") == "luminosity" and a.get("value") == "dark" for a in apps):
            dark_file = fn
            break
        if fallback_file is None:
            fallback_file = fn
    chosen = dark_file or fallback_file
    if not chosen:
        return None
    p = imageset_dir / chosen
    return p if p.is_file() else None


def find_single_svg(imageset_dir: Path) -> Path | None:
    svgs = sorted(imageset_dir.glob("*.svg"))
    return svgs[0] if svgs else None


def render_svg_chrome(chrome: str, svg_path: Path, out_png: Path, w: int, h: int, tmp_dir: Path) -> None:
    svg_uri = "file://" + urllib.parse.quote(str(svg_path.resolve()))
    html = (
        "<!doctype html><html><head><meta charset='utf-8'>"
        "<style>"
        f"html,body{{margin:0;padding:0;width:{w}px;height:{h}px;background:transparent;overflow:hidden;}}"
        f"img{{display:block;width:{w}px;height:{h}px;object-fit:contain;}}"
        "</style></head><body>"
        f"<img src='{svg_uri}'/>"
        "</body></html>"
    )
    html_file = tmp_dir / f"{out_png.stem}.html"
    html_file.write_text(html, encoding="utf-8")
    html_uri = "file://" + urllib.parse.quote(str(html_file.resolve()))
    cmd = [
        chrome,
        "--headless=new",
        "--disable-gpu",
        "--no-sandbox",
        "--hide-scrollbars",
        "--force-device-scale-factor=1",
        "--default-background-color=00000000",
        f"--window-size={w},{h}",
        f"--screenshot={out_png}",
        html_uri,
    ]
    res = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    if res.returncode != 0 or not out_png.is_file():
        raise RuntimeError(
            f"Chrome failed for {out_png.name}: rc={res.returncode} "
            f"{res.stderr.decode('utf-8', 'replace')[:400]}"
        )


def main() -> int:
    if not DEFAULT_ASSETS_DIR.is_dir():
        print(f"ERROR: assets dir not found: {DEFAULT_ASSETS_DIR}", file=sys.stderr)
        return 1

    chrome = find_chrome()
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    jobs: list[tuple[Path, Path, int, int]] = []

    with tempfile.TemporaryDirectory(prefix="vmhud_icons_") as td:
        tmp_dir = Path(td)

        # 1. Traffic sign SVGs (96x96)
        for code_hex, imageset in SIGN_MAP.items():
            svg = find_single_svg(DEFAULT_ASSETS_DIR / f"{imageset}.imageset")
            if not svg:
                raise RuntimeError(f"Missing sign SVG for {imageset}")
            jobs.append((svg, OUT_DIR / f"s{code_hex}.png", 96, 96))

        # 2. Dark-mode lane arrow SVGs (48x64)
        for imageset_dir in sorted(DEFAULT_ASSETS_DIR.glob("lane_*.imageset")):
            svg = find_lane_dark_svg(imageset_dir)
            if not svg:
                raise RuntimeError(f"Missing lane SVG in {imageset_dir}")
            out_name = imageset_dir.stem + ".png"
            jobs.append((svg, OUT_DIR / out_name, 48, 64))

        # 3. Speed-limit & speed circle templates (96x96)
        for name, content in RING_SVGS.items():
            svg_p = tmp_dir / f"{name}.svg"
            svg_p.write_text(content, encoding="utf-8")
            jobs.append((svg_p, OUT_DIR / f"{name}.png", 96, 96))

        # 4. Mode 5 (Ultra) maneuver arrows (72x72)
        for name, content in NAV_SVGS.items():
            svg_p = tmp_dir / f"{name}.svg"
            svg_p.write_text(content, encoding="utf-8")
            jobs.append((svg_p, OUT_DIR / f"{name}.png", 72, 72))

        for svg_p, out_p, w, h in jobs:
            render_svg_chrome(chrome, svg_p, out_p, w, h, tmp_dir)

    # Verify transparency & dimensions
    bad = []
    total_bytes = 0
    for _, out_p, w, h in jobs:
        rw, rh, ctype, alpha0 = read_png_rgba_corner_and_size(out_p)
        total_bytes += out_p.stat().st_size
        if rw != w or rh != h or ctype != 6 or alpha0 != 0:
            bad.append((out_p.name, rw, rh, ctype, alpha0))

    if bad:
        print("ERROR: transparency/size verification failed:", file=sys.stderr)
        for row in bad:
            print(f"  {row}", file=sys.stderr)
        return 1

    print(f"Exported {len(jobs)} transparent RGBA PNG icons ({total_bytes // 1024} KiB) -> {OUT_DIR}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
