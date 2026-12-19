#!/usr/bin/env python3
"""Prepare the 4K textures for the FIXED Earth scene (shared by Vortex test and Blender reference).

Matches tests/vortex_earth_xian_la_video.cpp exactly:
  earth_color_albedo_4k.png     : linear(color_srgb) * (1 - landOceanMask) re-encoded to sRGB (ocean black diffuse)
  earth_roughness_fixed_4k.png  : mapRange(mask, 0..1 -> 1.0..0.1) = 1 - 0.9*mask (land matte, ocean glossy)
  earth_clouds_alpha_4k.png     : RGB white, A = sRGB-linearised cloud luminance (8-bit)
  earth_nightlights_4k.png      : raw copy of the nightlights texture (non-colour; Blackbody 3500K emission colour)
"""
import argparse
import json
import os

import numpy as np
from PIL import Image


def srgb_to_linear(c):
    c = np.clip(c, 0.0, 1.0)
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)


def linear_to_byte(v):
    return np.clip(v, 0.0, 1.0) * 255.0 + 0.5


def byte_from_linear(v):
    return np.clip(linear_to_byte(v), 0, 255).astype(np.uint8)


def srgb_byte_from_linear(v):
    v = np.clip(v, 0.0, 1.0)
    s = np.where(v <= 0.0031308, v * 12.92, 1.055 * np.power(v, 1.0 / 2.4) - 0.055)
    return np.clip(s * 255.0 + 0.5, 0, 255).astype(np.uint8)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--outdir", default="/home/friendships666/StuCanvas-Reborn/exports/earth_fixed/mid")
    args = ap.parse_args()
    os.makedirs(args.outdir, exist_ok=True)

    color = np.asarray(Image.open("/tmp/earth_color_4k.png").convert("RGBA")).astype(np.float64)
    mask = np.asarray(Image.open("/tmp/earth_roughness_4k.png").convert("RGBA")).astype(np.float64)
    cloud = np.asarray(Image.open("/tmp/earth_clouds_4k.png").convert("RGBA")).astype(np.float64)
    night = Image.open("/tmp/earth_nightlights_4k.png").convert("RGB")

    m = mask[..., 0] / 255.0
    out_color = np.zeros_like(color)
    for c in range(3):
        lin = srgb_to_linear(color[..., c] / 255.0) * (1.0 - m)
        out_color[..., c] = srgb_byte_from_linear(lin)
    out_color[..., 3] = 255
    Image.fromarray(out_color.astype(np.uint8), "RGBA").save(os.path.join(args.outdir, "earth_color_albedo_4k.png"))

    rb = byte_from_linear(1.0 - 0.9 * m)
    rough = np.stack([rb, rb, rb, np.full_like(rb, 255)], axis=-1)
    Image.fromarray(rough, "RGBA").save(os.path.join(args.outdir, "earth_roughness_fixed_4k.png"))

    ca = byte_from_linear(srgb_to_linear(cloud[..., 0] / 255.0))
    cloud_rgba = np.stack([np.full_like(ca, 255), np.full_like(ca, 255), np.full_like(ca, 255), ca], axis=-1)
    Image.fromarray(cloud_rgba, "RGBA").save(os.path.join(args.outdir, "earth_clouds_alpha_4k.png"))

    night.save(os.path.join(args.outdir, "earth_nightlights_4k.png"))

    # Reuse the exact Vortex video frame parameters, updated to the fixed material values.
    src_params = "/home/friendships666/StuCanvas-Reborn/exports/earth_unified/mid/frame_params.json"
    with open(src_params) as f:
        params = json.load(f)
    params["earthIor"] = 1.45
    params["cloudRadius"] = 1.00314
    params["cloudRoughness"] = 1.0
    params["earthBaseColorTint"] = [1.0, 1.0, 1.0]
    params["emissiveColor"] = [1.564, 0.892, 0.406]
    params["emissiveIntensity"] = 1.0
    with open(os.path.join(args.outdir, "frame_params.json"), "w") as f:
        json.dump(params, f, indent=2)
    print("wrote fixed 4K textures to", args.outdir)


if __name__ == "__main__":
    main()
