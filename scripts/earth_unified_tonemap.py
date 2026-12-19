#!/usr/bin/env python3
"""Apply the exact Vortex display transform to a Blender linear EXR and compare with a Vortex PNG.

Vortex pipeline (device/postprocess.cu aces_tonemap + tonemap_rgba8_kernel):
  hdr = linear * 2^exposureEv   (exposure_scale is folded into camera ray weight in render.cu)
  mapped = agx_approx(hdr)      (log2 encode, degree-6 contrast polynomial, inset/outset, saturation 1.14, gamma 2.65)
  display = pow(mapped, 1/2.2)
  byte = clamp(display*255 + 0.5, 0, 255)
"""
import argparse
import json
import os

import numpy as np
from PIL import Image


def agx_contrast_approx(x):
    x2 = x * x
    x4 = x2 * x2
    return 15.5 * x4 * x2 - 40.14 * x4 * x + 31.96 * x4 - 6.868 * x2 * x + 0.4298 * x2 + 0.1191 * x - 0.00232


def vortex_tonemap(x):
    """x: HxWx3 float linear (post exposure). Returns HxWx3 display value in [0,1]."""
    c = np.maximum(x.astype(np.float64), 0.0)
    r, g, b = c[..., 0], c[..., 1], c[..., 2]
    vx = 0.84247906 * r + 0.07843360 * g + 0.07922375 * b
    vy = 0.04232824 * r + 0.87846864 * g + 0.07916613 * b
    vz = 0.04237565 * r + 0.07843360 * g + 0.87914297 * b
    v = np.stack([vx, vy, vz], axis=-1)
    v = np.clip((np.log2(np.maximum(v, 1.0e-10)) + 12.47393) / 16.5, 0.0, 1.0)
    v = agx_contrast_approx(v)
    ox = 1.19687901 * v[..., 0] - 0.09802088 * v[..., 1] - 0.09902974 * v[..., 2]
    oy = -0.05289685 * v[..., 0] + 1.15190313 * v[..., 1] - 0.09896118 * v[..., 2]
    oz = -0.05297164 * v[..., 0] - 0.09804345 * v[..., 1] + 1.15107367 * v[..., 2]
    out = np.clip(np.stack([ox, oy, oz], axis=-1), 0.0, 1.0)
    luma = 0.2126 * out[..., 0] + 0.7152 * out[..., 1] + 0.0722 * out[..., 2]
    out = np.clip(luma[..., None] + (out - luma[..., None]) * 1.14, 0.0, 1.0)
    return np.power(out, 2.65)


def read_exr(path):
    import OpenEXR
    f = OpenEXR.File(path)
    channels = f.channels()
    names = list(channels.keys())
    if names == ["RGB"]:
        return channels["RGB"].pixels.astype(np.float64)
    if set("RGB") <= {n.split(".")[0] for n in names}:
        def get(c):
            for n in names:
                if n == c or n.startswith(c + "."):
                    return channels[n].pixels.astype(np.float64)
        r, g, b = get("R"), get("G"), get("B")
        return np.stack([r, g, b], axis=-1)
    raise RuntimeError(f"unexpected EXR channels: {names}")


def to_png_bytes(display):
    return np.clip(display * 255.0 + 0.5, 0, 255).astype(np.uint8)


def image_stats(a_uint8_float):
    """a: HxWx3 float in [0,1]."""
    lum = 0.2126 * a_uint8_float[..., 0] + 0.7152 * a_uint8_float[..., 1] + 0.0722 * a_uint8_float[..., 2]
    # simple HF energy: luminance minus 3x3 box blur
    k = 3
    pad = np.pad(lum, k // 2, mode="edge")
    blur = sum(pad[i:i + lum.shape[0], j:j + lum.shape[1]]
               for i in range(k) for j in range(k)) / (k * k)
    hf = np.abs(lum - blur)
    mask = lum > 0.02
    return {
        "mean_lum": float(lum.mean()),
        "masked_frac": float(mask.mean()),
        "hf_masked": float(hf[mask].mean()) if mask.any() else 0.0,
        "hf_all": float(hf.mean()),
        "p99_lum": float(np.percentile(lum, 99)),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--exr", required=True)
    ap.add_argument("--out", default="")
    ap.add_argument("--exposure-ev", type=float, default=1.05)
    ap.add_argument("--compare", default="")
    ap.add_argument("--stats-json", default="")
    args = ap.parse_args()

    lin = read_exr(args.exr)
    hdr = lin * (2.0 ** args.exposure_ev)
    disp = vortex_tonemap(hdr)
    rgb = disp ** (1.0 / 2.2)
    bytes_img = to_png_bytes(rgb)
    out_png = args.out or os.path.splitext(args.exr)[0] + "_vortex_tonemap.png"
    Image.fromarray(bytes_img, "RGB").save(out_png)
    print("wrote", out_png, bytes_img.shape)

    res = {"exr": args.exr, "png": out_png, "stats": image_stats(bytes_img.astype(np.float64) / 255.0)}
    if args.compare:
        ref = np.asarray(Image.open(args.compare).convert("RGB"))
        if ref.shape == bytes_img.shape:
            a = bytes_img.astype(np.float64) / 255.0
            b = ref.astype(np.float64) / 255.0
            diff = a - b
            res["compare"] = {
                "path": args.compare,
                "rmse": float(np.sqrt((diff ** 2).mean())),
                "mae": float(np.abs(diff).mean()),
                "ref_stats": image_stats(b),
                "ours_stats": image_stats(a),
                "rmse_lum": float(np.sqrt(((diff @ np.array([0.2126, 0.7152, 0.0722])) ** 2).mean())),
            }
            print(json.dumps(res["compare"], indent=2))
        else:
            print("compare shape mismatch", ref.shape, bytes_img.shape)
    if args.stats_json:
        with open(args.stats_json, "w") as f:
            json.dump(res, f, indent=2)


if __name__ == "__main__":
    main()
