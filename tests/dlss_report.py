"""Analyze StuCanvas Vortex DLSS benchmark renders.

Usage:
  python3 tests/dlss_report.py <benchmark_output_dir>

Reads timings.csv plus the rendered PNGs, compares every shot against the
64-spp native OptiX-denoised reference, and writes report.md + report_visual.png.
"""
import csv
import math
import os
import sys

import numpy as np
from PIL import Image, ImageDraw
from scipy.ndimage import gaussian_filter, laplace

out_dir = sys.argv[1] if len(sys.argv) > 1 else "exports/dlss_benchmark"
ref_path = os.path.join(out_dir, "00_ref_native_64_denoise.png")

with open(os.path.join(out_dir, "timings.csv"), newline="") as f:
    timing_rows = list(csv.DictReader(f))
timing_by_name = {row["name"]: row for row in timing_rows}


def load_rgb(name):
    im = Image.open(os.path.join(out_dir, name + ".png")).convert("RGB")
    return im, np.asarray(im, dtype=np.float64) / 255.0


def luminance(rgb):
    return 0.2126 * rgb[..., 0] + 0.7152 * rgb[..., 1] + 0.0722 * rgb[..., 2]


def ssim_luma(a, b):
    c1, c2 = 0.01 ** 2, 0.03 ** 2
    blur = lambda x: gaussian_filter(x, sigma=1.5, mode="reflect")
    la, lb = luminance(a), luminance(b)
    mu_a, mu_b = blur(la), blur(lb)
    var_a = blur(la * la) - mu_a * mu_a
    var_b = blur(lb * lb) - mu_b * mu_b
    cov = blur(la * lb) - mu_a * mu_b
    smap = ((2 * mu_a * mu_b + c1) * (2 * cov + c2)) / (
        (mu_a * mu_a + mu_b * mu_b + c1) * (var_a + var_b + c2)
    )
    return float(smap.mean())


def metrics(im_rgb, ref_rgb):
    mae = float(np.abs(im_rgb - ref_rgb).mean())
    mse = float(((im_rgb - ref_rgb) ** 2).mean())
    psnr = 10.0 * math.log10(1.0 / mse) if mse > 0.0 else 99.0
    ssim = ssim_luma(im_rgb, ref_rgb)
    lum = luminance(im_rgb)
    lum_ref = luminance(ref_rgb)
    sharp = float(np.abs(laplace(lum)).mean())
    sharp_ref = float(np.abs(laplace(lum_ref)).mean())
    hf = float(np.std(lum - gaussian_filter(lum, sigma=1.0, mode="reflect")))
    hf_ref = float(np.std(lum_ref - gaussian_filter(lum_ref, sigma=1.0, mode="reflect")))
    return {
        "mae": mae,
        "psnr": psnr,
        "ssim": ssim,
        "mean_lum": float(lum.mean()),
        "lum_ratio": float(lum.mean() / max(lum_ref.mean(), 1e-9)),
        "sharp_ratio": sharp / max(sharp_ref, 1e-9),
        "hf_ratio": hf / max(hf_ref, 1e-9),
        "mean_rgb": im_rgb.mean(axis=(0, 1)),
    }


ref_im, ref_rgb = load_rgb("00_ref_native_64_denoise")

names = sorted(
    f[:-4]
    for f in os.listdir(out_dir)
    if f.endswith(".png") and not f.endswith("_f1.png") and not f.startswith(("report_", "cmp_"))
)

rows = []
for name in names:
    _, rgb = load_rgb(name)
    m = metrics(rgb, ref_rgb)
    t = timing_by_name.get(name, {})
    rows.append((name, m, t))


def pair_metrics(a_name, b_name):
    _, a_rgb = load_rgb(a_name)
    _, b_rgb = load_rgb(b_name)
    return metrics(a_rgb, b_rgb)

# --- temporal (history) gain: first frame (no history) vs steady-state frame ---
temporal_rows = []
for name in names:
    f1_name = name + "_f1"
    if f1_name in timing_by_name or os.path.exists(os.path.join(out_dir, f1_name + ".png")):
        if not os.path.exists(os.path.join(out_dir, f1_name + ".png")):
            continue
        _, f1_rgb = load_rgb(f1_name)
        _, steady_rgb = load_rgb(name)
        m_f1 = metrics(f1_rgb, ref_rgb)
        m_st = metrics(steady_rgb, ref_rgb)
        m_self = metrics(steady_rgb, f1_rgb)
        temporal_rows.append((name, m_f1["psnr"], m_st["psnr"], m_self["mae"], m_self["psnr"]))
    elif name.endswith("_f1") is False and os.path.exists(os.path.join(out_dir, name + "_f1.png")):
        pass

# --- DLSS 5 bypass object isolation ---
bypass_info = None
bypass_path = "33_dlss5_guided_natural_bypass_orb1"
plain_path = "31_dlss5_guided_natural_faithful_quality"
if os.path.exists(os.path.join(out_dir, bypass_path + ".png")) and os.path.exists(os.path.join(out_dir, plain_path + ".png")):
    _, bypass_rgb = load_rgb(bypass_path)
    _, plain_rgb = load_rgb(plain_path)
    # Project gold orb sphere (center (-0.85,-0.80,-0.55), radius 0.45) to screen.
    eye = np.array([0.0, 0.85, 3.85])
    target = np.array([0.0, -0.25, 0.0])
    up = np.array([0.0, 1.0, 0.0])
    fwd = target - eye
    fwd /= np.linalg.norm(fwd)
    right = np.cross(fwd, up)
    right /= np.linalg.norm(right)
    cam_up = np.cross(right, fwd)
    fov_y = math.radians(40.0)
    aspect = 1280.0 / 720.0
    center = np.array([-0.85, -0.80, -0.55])
    rel = center - eye
    depth = float(np.dot(rel, fwd))
    ndc_x = float(np.dot(rel, right)) / (depth * math.tan(fov_y * 0.5) * aspect)
    ndc_y = float(np.dot(rel, cam_up)) / (depth * math.tan(fov_y * 0.5))
    cx = (ndc_x * 0.5 + 0.5) * 1280.0
    cy = (1.0 - (ndc_y * 0.5 + 0.5)) * 720.0
    radius_px = (0.45 / depth) / (2.0 * math.tan(fov_y * 0.5)) * 720.0
    yy, xx = np.mgrid[0:720, 0:1280]
    orb_mask = ((xx - cx) ** 2 + (yy - cy) ** 2) <= radius_px ** 2
    diff = np.abs(bypass_rgb - plain_rgb)
    bypass_info = {
        "center_px": (cx, cy),
        "radius_px": radius_px,
        "inside_mae": float(diff[orb_mask].mean()),
        "outside_mae": float(diff[~orb_mask].mean()),
        "inside_changed_frac": float((diff[orb_mask].mean(axis=-1) > 1.0 / 255.0).mean()),
        "outside_changed_frac": float((diff[~orb_mask].mean(axis=-1) > 1.0 / 255.0).mean()),
        "inside_nonzero_frac": float((diff[orb_mask].max(axis=-1) > 0.0).mean()),
        "outside_nonzero_frac": float((diff[~orb_mask].max(axis=-1) > 0.0).mean()),
        "inside_max": float(diff[orb_mask].max()),
        "outside_max": float(diff[~orb_mask].max()),
    }

# --- MFG midpoint comparison ---
mfg_info = None
if os.path.exists(os.path.join(out_dir, "35_dlss5_mfg_x4_mid.png")) and os.path.exists(
    os.path.join(out_dir, "36_dlss45_rr_quality_midpoint.png")
):
    _, mfg_rgb = load_rgb("35_dlss5_mfg_x4_mid")
    _, mid_rgb = load_rgb("36_dlss45_rr_quality_midpoint")
    _, start_rgb = load_rgb("16_dlss45_rr_quality")
    m_vs_mid = metrics(mfg_rgb, mid_rgb)
    m_vs_start = metrics(mfg_rgb, start_rgb)
    m_mid_vs_start = metrics(mid_rgb, start_rgb)
    mfg_info = {
        "mfg_vs_mid": m_vs_mid,
        "mfg_vs_start": m_vs_start,
        "mid_vs_start": m_mid_vs_start,
    }

# --- Markdown report ---
md = []
md.append("# Vortex Official NVIDIA DLSS 4.5 Benchmark Report (NGX SDK 310.9.16)")
md.append("")
md.append(f"Output directory: `{out_dir}`")
md.append("")
md.append("## Image quality vs 64-spp native + OptiX denoise reference")
md.append("")
md.append("| Shot | Internal Res | SPP | Avg ms | MAE↓ | PSNR↑ | SSIM↑ | Lum ratio | Sharpness× | HF energy× | Mean RGB |")
md.append("|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|")
for name, m, t in rows:
    res = f"{t.get('internal_width', '?')}x{t.get('internal_height', '?')}" if t else "?"
    spp = t.get("spp", "?") if t else "?"
    avg = float(t.get("avg_ms", "nan")) if t else float("nan")
    cam_x = float(t.get("camera_offset_x", "0") or "0") if t else 0.0
    if abs(cam_x) > 1e-9:
        md.append(f"| {name} | {res} | {spp} | {avg:.1f} | n/a (camera moved x={cam_x:.2f}) | | | | | | |")
        continue
    rgb_str = "(" + ", ".join(f"{v:.3f}" for v in m["mean_rgb"]) + ")"
    md.append(
        f"| {name} | {res} | {spp} | {avg:.1f} | {m['mae']:.4f} | {m['psnr']:.2f} | "
        f"{m['ssim']:.4f} | {m['lum_ratio']:.3f} | {m['sharp_ratio']:.2f} | {m['hf_ratio']:.2f} | {rgb_str} |"
    )
md.append("")
md.append("## Speedup summary (same 8 spp but different internal render resolution)")
md.append("")
native_ref_ms = float(timing_by_name.get("01_native_8_denoise", {}).get("avg_ms", "nan"))
full_ref_ms = float(timing_by_name.get("00_ref_native_64_denoise", {}).get("avg_ms", "nan"))
md.append(f"| Shot | Avg ms | Internal res | Speedup vs 8spp full-res denoise ({native_ref_ms:.1f} ms) | Speedup vs 64spp reference ({full_ref_ms:.1f} ms) |")
md.append("|---|---:|---|---:|---:|")
for name, _m, t in rows:
    if not t:
        continue
    avg = float(t.get("avg_ms", "nan"))
    res = f"{t.get('internal_width', '?')}x{t.get('internal_height', '?')}"
    md.append(
        f"| {name} | {avg:.1f} | {res} | {native_ref_ms / max(avg, 1e-9):.2f}× | {full_ref_ms / max(avg, 1e-9):.2f}× |"
    )
md.append("")
md.append("## DLSS 4.5 vs DLSS 5 output differences (pairwise, not vs ref)")
md.append("")
md.append("| Pair | MAE | PSNR | SSIM | Lum ratio (B/A) |")
md.append("|---|---:|---:|---:|---:|")
for label, a_name, b_name in [
    ("SR Quality (11) vs RR Quality (21)", "11_dlss45_sr_quality", "21_dlss45_rr_quality"),
    ("RR Quality default (21) vs preset F (25)", "21_dlss45_rr_quality", "25_dlss45_rr_quality_preset_f"),
    ("RR Quality default (21) vs preset E (26)", "21_dlss45_rr_quality", "26_dlss45_rr_quality_preset_e"),
    ("RR Quality default (21) vs preset D (27)", "21_dlss45_rr_quality", "27_dlss45_rr_quality_preset_d"),
    ("RR Quality default (21) vs NeuralRendering alias (28)", "21_dlss45_rr_quality", "28_dlss45_neural_quality"),
    ("SR Quality raw (11) vs SR Quality + OptiX denoise (14)", "11_dlss45_sr_quality", "14_dlss45_sr_quality_denoise"),
    ("SR Quality default preset (11) vs preset J (15)", "11_dlss45_sr_quality", "15_dlss45_sr_quality_preset_j"),
]:
    if os.path.exists(os.path.join(out_dir, a_name + ".png")) and os.path.exists(os.path.join(out_dir, b_name + ".png")):
        pm = pair_metrics(a_name, b_name)
        md.append(
            f"| {label} | {pm['mae']:.5f} | {pm['psnr']:.2f} | {pm['ssim']:.4f} | {pm['lum_ratio']:.3f} |"
        )
md.append("")
md.append("## Temporal accumulation effect (first frame without history → steady frame)")
md.append("")
md.append("| Shot | PSNR f1 vs ref | PSNR steady vs ref | f1→steady MAE | f1→steady PSNR |")
md.append("|---|---:|---:|---:|---:|")
for name, p1, ps, mae_s, psnr_s in temporal_rows:
    md.append(f"| {name} | {p1:.2f} | {ps:.2f} | {mae_s:.4f} | {psnr_s:.2f} |")
md.append("")
if bypass_info:
    md.append("## DLSS 5 bypass mask (gold orb objectPassId=101 bypassed)")
    md.append("")
    md.append(
        f"Projected orb center=({bypass_info['center_px'][0]:.1f}, {bypass_info['center_px'][1]:.1f}) px, "
        f"radius={bypass_info['radius_px']:.1f} px"
    )
    md.append("")
    md.append("| Region | Mean abs diff | Max diff | Pixels >1/255 | Pixels any diff |")
    md.append("|---|---:|---:|---:|---:|")
    md.append(
        f"| Inside bypassed orb | {bypass_info['inside_mae']:.5f} | {bypass_info['inside_max']:.3f} | "
        f"{bypass_info['inside_changed_frac']:.3f} | {bypass_info['inside_nonzero_frac']:.3f} |"
    )
    md.append(
        f"| Outside bypassed orb | {bypass_info['outside_mae']:.6f} | {bypass_info['outside_max']:.3f} | "
        f"{bypass_info['outside_changed_frac']:.4f} | {bypass_info['outside_nonzero_frac']:.4f} |"
    )
    md.append("")
if mfg_info:
    md.append("## DLSS 5 MultiFrameGen X4 (interpolated t=0.5) vs true midpoint frame")
    md.append("")
    md.append("| Comparison | MAE | PSNR | SSIM |")
    md.append("|---|---:|---:|---:|")
    for label, key in [
        ("MFG t=0.5 vs true midpoint render", "mfg_vs_mid"),
        ("MFG t=0.5 vs start frame (t=0)", "mfg_vs_start"),
        ("true midpoint vs start frame (upper bound of motion)", "mid_vs_start"),
    ]:
        m = mfg_info[key]
        md.append(f"| {label} | {m['mae']:.4f} | {m['psnr']:.2f} | {m['ssim']:.4f} |")
    md.append("")

with open(os.path.join(out_dir, "report.md"), "w") as f:
    f.write("\n".join(md) + "\n")

# --- Visual composite: ref | DLSS4.5 RR Quality / DLSS5 Natural | DLSS5 Cinema (+ diff heatmaps) ---
panels = [
    ("00_ref_native_64_denoise", "Reference native 64spp + OptiX"),
    ("11_dlss45_sr_quality", "Official DLSS 4.5 SR Quality"),
    ("21_dlss45_rr_quality", "Official DLSS 4.5 RR Quality"),
    ("26_dlss45_rr_quality_preset_e", "Official DLSS 4.5 RR Quality (preset E)"),
]
if all(os.path.exists(os.path.join(out_dir, p[0] + ".png")) for p in panels):
    w, h = 1280, 720
    scale = 2  # 2x2 grid at half resolution
    cw, ch = w // scale, h // scale
    canvas = Image.new("RGB", (cw * 2, (ch + 24) * 2), (12, 14, 18))
    draw = ImageDraw.Draw(canvas)
    for i, (name, label) in enumerate(panels):
        im = Image.open(os.path.join(out_dir, name + ".png")).convert("RGB").resize((cw, ch), Image.Resampling.LANCZOS)
        _, rgb = load_rgb(name)
        m = metrics(rgb, ref_rgb)
        gx, gy = (i % 2) * cw, (i // 2) * (ch + 24)
        draw.text((gx + 8, gy + 5), f"{label} | PSNR {m['psnr']:.2f} SSIM {m['ssim']:.4f}", fill=(235, 235, 235))
        canvas.paste(im, (gx, gy + 24))
    canvas.save(os.path.join(out_dir, "report_visual.png"))
    # Diff heatmap composite for the same three DLSS shots vs reference
    diffs = []
    for name, label in panels[1:]:
        _, rgb = load_rgb(name)
        d = np.abs(rgb - ref_rgb).mean(axis=-1)
        d = np.clip(d * 8.0, 0.0, 1.0)
        heat = (np.stack([d, d * 0.45, np.zeros_like(d)], axis=-1) * 255.0).astype(np.uint8)
        dim = Image.fromarray(heat).resize((cw, ch), Image.Resampling.LANCZOS)
        diffs.append((dim, label))
    heat_canvas = Image.new("RGB", (cw * 3, ch + 24), (12, 14, 18))
    hd = ImageDraw.Draw(heat_canvas)
    for i, (dim, label) in enumerate(diffs):
        hd.text((i * cw + 8, 5), f"|diff|×8 vs ref: {label}", fill=(235, 235, 235))
        heat_canvas.paste(dim, (i * cw, 24))
    heat_canvas.save(os.path.join(out_dir, "report_diff_heatmaps.png"))

print("\n".join(md))
