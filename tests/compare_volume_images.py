"""Compare two rendered PNGs numerically and optionally write a side-by-side image.

Usage:
  python3 tests/compare_volume_images.py A.png B.png [labelA] [labelB] [composite.png]
"""
import sys
import numpy as np
from PIL import Image, ImageDraw
from scipy.ndimage import gaussian_filter

path_a = sys.argv[1]
path_b = sys.argv[2]
label_a = sys.argv[3] if len(sys.argv) > 3 else "A"
label_b = sys.argv[4] if len(sys.argv) > 4 else "B"
out_path = sys.argv[5] if len(sys.argv) > 5 else None

im_a = Image.open(path_a).convert("RGB")
im_b = Image.open(path_b).convert("RGB")
if im_b.size != im_a.size:
    im_b = im_b.resize(im_a.size, Image.Resampling.LANCZOS)
a = np.asarray(im_a, dtype=np.float64) / 255.0
b = np.asarray(im_b, dtype=np.float64) / 255.0

mad = np.abs(a - b).mean()
mse = ((a - b) ** 2).mean()
psnr = 10.0 * np.log10(1.0 / mse) if mse > 0.0 else 99.0
la = 0.2126 * a[..., 0] + 0.7152 * a[..., 1] + 0.0722 * a[..., 2]
lb = 0.2126 * b[..., 0] + 0.7152 * b[..., 1] + 0.0722 * b[..., 2]
# Windowed SSIM on luminance, sigma=1.5, standard C1/C2.
c1, c2 = 0.01 ** 2, 0.03 ** 2
blur = lambda x: gaussian_filter(x, sigma=1.5, mode="reflect")
mu_a, mu_b = blur(la), blur(lb)
var_a = blur(la * la) - mu_a * mu_a
var_b = blur(lb * lb) - mu_b * mu_b
cov = blur(la * lb) - mu_a * mu_b
ssim_map = ((2 * mu_a * mu_b + c1) * (2 * cov + c2)) / (
    (mu_a * mu_a + mu_b * mu_b + c1) * (var_a + var_b + c2)
)
ssim = float(ssim_map.mean())

print(f"A={path_a} mean_lum={la.mean():.4f} mean_rgb={a.mean(axis=(0, 1))}")
print(f"B={path_b} mean_lum={lb.mean():.4f} mean_rgb={b.mean(axis=(0, 1))}")
print(f"MAE={mad:.5f} PSNR={psnr:.2f} dB windowed_SSIM={ssim:.5f} lum_ratio={la.mean() / max(lb.mean(), 1e-9):.4f}")

if out_path:
    w, h = im_a.size
    canvas = Image.new("RGB", (w * 2, h + 28), (12, 14, 18))
    canvas.paste(im_a, (0, 28))
    canvas.paste(im_b, (w, 28))
    draw = ImageDraw.Draw(canvas)
    draw.text((12, 7), f"{label_a}  |  PSNR {psnr:.2f} dB  SSIM {ssim:.4f}", fill=(235, 235, 235))
    draw.text((w + 12, 7), f"{label_b}  |  mean lum {lb.mean():.3f}", fill=(235, 235, 235))
    canvas.save(out_path)
