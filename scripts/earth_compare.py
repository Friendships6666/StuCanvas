#!/usr/bin/env python3
"""Compare Vortex and Cycles renders of the (unified / fixed) Earth scene.

Usage:
  python3 scripts/earth_compare.py --dir exports/earth_fixed/mid --gt cycles_s512_raw_vortex_tonemap.png \
      --images vortex_raw_s16_mid.png vortex_optix_s16_mid.png cycles_s16_raw_vortex_tonemap.png \
               cycles_s16_oidn_vortex_tonemap.png cycles_s16_optixden_vortex_tonemap.png
"""
import argparse
import json
import os

import numpy as np
from PIL import Image


def lum(a):
    return 0.2126 * a[..., 0] + 0.7152 * a[..., 1] + 0.0722 * a[..., 2]


def box3(x):
    p = np.pad(x, 1, mode="edge")
    return sum(p[i:i + x.shape[0], j:j + x.shape[1]] for i in range(3) for j in range(3)) / 9.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", required=True)
    ap.add_argument("--gt", required=True)
    ap.add_argument("--images", nargs="+", required=True)
    ap.add_argument("--json", default="")
    ap.add_argument("--sheet", default="")
    args = ap.parse_args()

    d = args.dir
    load = lambda name: np.asarray(Image.open(os.path.join(d, name)).convert("RGB")).astype(np.float64) / 255.0
    gt = load(args.gt)
    L = lum(gt)
    obj = L > 0.035
    ys, xs = np.where(obj)
    cy, cx = ys.mean(), xs.mean()
    r = np.sqrt(obj.sum() / np.pi)
    Y, X = np.mgrid[0:L.shape[0], 0:L.shape[1]]
    rr = np.sqrt((X - cx) ** 2 + (Y - cy) ** 2)
    disk = rr < 0.95 * r
    ring = (rr > 1.00 * r) & (rr < 1.06 * r)
    rd = ring & (L < 0.06) & (L > 0.012)
    hg = L - box3(L)

    results = {}
    print(f"{'image':38s} {'rmseL':>7s} {'diskRMSE':>8s} {'ringRMSE':>8s} {'hf':>6s} {'hfcorr':>6s} {'diskMean':>8s} {'ringMean':>8s}")
    for name in args.images:
        a = load(name)
        l = lum(a)
        dl = l - L
        h = l - box3(l)
        m = {
            "rmse_lum": float(np.sqrt((dl ** 2).mean())),
            "disk_rmse": float(np.sqrt((dl[disk] ** 2).mean())),
            "ring_rmse": float(np.sqrt((dl[ring] ** 2).mean())),
            "ring_dark_rmse": float(np.sqrt((dl[rd] ** 2).mean())),
            "hf_disk": float(np.abs(h[disk]).mean()),
            "hf_corr_disk": float(np.corrcoef(h[disk], hg[disk])[0, 1]),
            "disk_mean": float(l[disk].mean()),
            "ring_mean": float(l[ring].mean()),
        }
        results[name] = m
        print(f"{name:38s} {m['rmse_lum']:7.4f} {m['disk_rmse']:8.4f} {m['ring_rmse']:8.4f} "
              f"{m['hf_disk']:6.4f} {m['hf_corr_disk']:6.3f} {m['disk_mean']:8.4f} {m['ring_mean']:8.4f}  (gt disk {L[disk].mean():.4f} ring {L[ring].mean():.4f})")
    if args.json:
        with open(args.json, "w") as f:
            json.dump(results, f, indent=2)
    if args.sheet:
        # 2x3 contact sheet: gt + first five images, plus limb crops
        names = [args.gt] + args.images[:5]
        w, hgt = 1280, 720
        sheet = Image.new("RGB", (w * 3, hgt * 2))
        for i, nm in enumerate(names[:6]):
            im = Image.open(os.path.join(d, nm)).convert("RGB").resize((w, hgt), Image.LANCZOS)
            sheet.paste(im, ((i % 3) * w, (i // 3) * hgt))
        sheet.save(args.sheet)
        print("wrote", args.sheet)


if __name__ == "__main__":
    main()
