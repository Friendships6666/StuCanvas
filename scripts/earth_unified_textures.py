#!/usr/bin/env python3
"""Prepare 2K textures + frame parameters that exactly match the Vortex earth video scene.

Vortex (tests/vortex_earth_xian_la_video.cpp) loads:
  /tmp/earth_{color,roughness,clouds,nightlights}_4k.png  (4096x2048)
then calls downsampleHalf() (nearest 2x2 decimation -> 2048x1024) and uploads:
  color      : RGBA, sRGB=true
  roughness  : RGBA, sRGB=false
  clouds     : RGBA with luminanceToAlpha=true (A = R), sRGB=false
  nightlights: RGBA, sRGB=true, masked per frame by buildMaskedNightlights()

This script reproduces those exact 2048x1024 byte arrays and writes them to
exports/earth_unified/<frame>/ so the Blender/Cycles reference renders the same inputs.
"""
import argparse
import json
import math
import os

import numpy as np
from PIL import Image

SUN_TRAVEL_DIR = np.array([-0.70, -0.32, 0.64], dtype=np.float64)
TILT_DEG = -18.0
YAW_XIAN = -108.94
YAW_LA = -241.76


def cubic_bezier_ease(u, x1, y1, x2, y2):
    u = min(max(u, 0.0), 1.0)
    lo, hi = 0.0, 1.0
    for _ in range(24):
        mid = 0.5 * (lo + hi)
        it = 1.0 - mid
        x = 3.0 * it * it * mid * x1 + 3.0 * it * mid * mid * x2 + mid * mid * mid
        if x < u:
            lo = mid
        else:
            hi = mid
    t = 0.5 * (lo + hi)
    it = 1.0 - t
    return 3.0 * it * it * t * y1 + 3.0 * it * t * t * y2 + t * t * t


def smoothstep(e0, e1, x):
    t = np.clip((x - e0) / (e1 - e0), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def frame_params(u):
    ease_rot = cubic_bezier_ease(u, 0.42, 0.0, 0.18, 1.0)
    arc = math.sin(math.pi * cubic_bezier_ease(u, 0.45, 0.0, 0.55, 1.0))
    yaw = YAW_XIAN + (YAW_LA - YAW_XIAN) * ease_rot
    cloud_yaw = yaw + 6.0 * ease_rot
    cam = [0.22 * arc,
           0.68 + 0.18 * arc - 0.04 * ease_rot,
           2.05 + 1.15 * arc - 0.10 * ease_rot]
    target = [0.0, 0.40 * (1.0 - arc), 0.22 * (1.0 - arc)]
    fov = 37.0 + 6.0 * arc - 1.5 * ease_rot
    return {
        "u": u,
        "easeRot": ease_rot,
        "arc": arc,
        "yawDeg": yaw,
        "cloudYawDeg": cloud_yaw,
        "tiltDeg": TILT_DEG,
        "camEye": cam,
        "camTarget": target,
        "camUp": [0.0, 1.0, 0.0],
        "fovDeg": fov,
        "sunTravelDir": SUN_TRAVEL_DIR.tolist(),
        "sunColor": [1.0, 0.97, 0.92],
        "sunIntensity": 14.0,
        "sunAngularDiameterDeg": 0.53,
        "skyColor": [0.004, 0.008, 0.020],
        "iblIntensity": 0.15,
        "exposureEv": 1.05,
        "earthBaseColorTint": [1.0, 1.06, 0.94],
        "earthRoughness": 1.0,
        "earthIor": 1.36,
        "emissiveColor": [1.0, 0.72, 0.36],
        "emissiveIntensity": 4.2,
        "cloudRoughness": 0.90,
        "cloudRadius": 1.010,
        "earthRadius": 1.0,
        "atmoInnerR": 1.000,
        "atmoOuterR": 1.055,
        "atmoDensityScale": 2.0,
        "atmoScatterColor": [0.0975, 0.2507, 0.8008],
        "atmoAbsorptionColor": [0.0, 0.0, 0.0],
        "atmoAnisotropy": 0.0,
        "atmoRayleighWeight": 1.0,
        "volumeBounces": 2,
        "maxBounces": 8,
        "width": 2560,
        "height": 1440,
    }


def downsample_half(img: Image.Image) -> Image.Image:
    a = np.asarray(img.convert("RGBA"))
    h, w = a.shape[0] // 2, a.shape[1] // 2
    # Vortex downsampleHalf: sy = min(y*2, h-1), sx = min(x*2, w-1) -> picks top-left texel of each 2x2
    out = a[0:2 * h:2, 0:2 * w:2, :]
    return Image.fromarray(out, mode="RGBA")


def masked_nightlights(base_rgba: np.ndarray, yaw_deg: float, tilt_deg: float) -> np.ndarray:
    """Exact port of buildMaskedNightlights() from tests/vortex_earth_xian_la_video.cpp."""
    h, w = base_rgba.shape[:2]
    cy, sy = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    cz, sz = math.cos(math.radians(tilt_deg)), math.sin(math.radians(tilt_deg))
    l = -SUN_TRAVEL_DIR
    l = l / np.linalg.norm(l)
    lx, ly, lz = l
    iy = np.arange(h, dtype=np.float64)
    ix = np.arange(w, dtype=np.float64)
    v = (iy + 0.5) / h
    lat = v * math.pi
    sin_lat = np.sin(lat)[:, None]
    cos_lat = np.cos(lat)[:, None]
    uu = (ix + 0.5) / w
    lon = (uu - 0.5) * 2.0 * math.pi
    sin_lon = np.sin(lon)[None, :]
    cos_lon = np.cos(lon)[None, :]
    nx = sin_lat * sin_lon
    ny = cos_lat * np.ones_like(sin_lon)
    nz = sin_lat * cos_lon
    x1 = nx * cy + nz * sy
    z1 = -nx * sy + nz * cy
    xw = x1 * cz - ny * sz
    yw = x1 * sz + ny * cz
    ndotl = xw * lx + yw * ly + z1 * lz
    mask = 1.0 - smoothstep(-0.10, 0.06, ndotl)
    out = base_rgba.copy()
    for c in range(3):
        out[:, :, c] = (base_rgba[:, :, c].astype(np.float64) * mask).astype(np.uint8)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--frame", choices=["start", "mid", "end"], default="mid")
    ap.add_argument("--texdir", default="/tmp")
    ap.add_argument("--outdir", default="/home/friendships666/StuCanvas-Reborn/exports/earth_unified")
    args = ap.parse_args()

    u = {"start": 0.0, "mid": 0.5, "end": 1.0}[args.frame]
    params = frame_params(u)
    outdir = os.path.join(args.outdir, args.frame)
    os.makedirs(outdir, exist_ok=True)
    with open(os.path.join(outdir, "frame_params.json"), "w") as f:
        json.dump(params, f, indent=2)

    def load2k(name):
        p = os.path.join(args.texdir, name)
        img = downsample_half(Image.open(p))
        assert img.size == (2048, 1024), img.size
        return img

    color = load2k("earth_color_4k.png")
    color.save(os.path.join(outdir, "earth_color_2k.png"))

    rough = load2k("earth_roughness_4k.png").convert("RGB")
    rough.save(os.path.join(outdir, "earth_roughness_2k.png"))

    cloud = load2k("earth_clouds_4k.png")
    cloud_a = np.asarray(cloud.convert("L"))
    cloud.save(os.path.join(outdir, "earth_clouds_2k.png"))

    night = load2k("earth_nightlights_4k.png")
    night_rgba = np.asarray(night.convert("RGBA"))
    night_masked = masked_nightlights(night_rgba, params["yawDeg"], params["tiltDeg"])
    Image.fromarray(night_masked, mode="RGBA").save(os.path.join(outdir, "earth_nightlights_masked_2k.png"))

    np.save(os.path.join(outdir, "earth_cloud_alpha_2k.npy"), cloud_a)
    print("frame", args.frame, "yaw", params["yawDeg"], "cloudYaw", params["cloudYawDeg"],
          "cam", params["camEye"], "fov", params["fovDeg"])
    print("wrote textures to", outdir)


if __name__ == "__main__":
    main()
