"""Run the Vortex vs Cycles volume matrix and write a comparison report.

Usage:
  python3 tests/run_volume_matrix.py [output_dir]

Requires the build-clang-dev/stucanvas_vortex_volume_matrix binary and Blender
5.3 with the Cycles Python API on PATH.
"""
import os
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
out_dir = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "exports" / "volume_task" / "matrix"
out_dir.mkdir(parents=True, exist_ok=True)
vdb = out_dir / "smoke.vdb"

cases = ["smoke", "smoke_back", "rayleigh_smoke", "emission_smoke", "homogeneous_fog",
         "pure_absorption", "emission", "rayleigh", "overlap"]
res_x, res_y, spp, volume_bounces = "960", "540", "32", "2"

rows = []
for case in cases:
    v_img = out_dir / f"v_{case}.png"
    c_img = out_dir / f"c_{case}.png"
    v_log = out_dir / f"v_{case}.log"
    c_log = out_dir / f"c_{case}.log"
    with v_log.open("w") as log:
        subprocess.run([str(ROOT / "build-clang-dev" / "stucanvas_vortex_volume_matrix"),
                        case, str(v_img), str(vdb), res_x, res_y, spp, "6", volume_bounces],
                       cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, check=True)
    with c_log.open("w") as log:
        subprocess.run(["blender", "-b", "--factory-startup", "--python",
                        str(ROOT / "tests" / "cycles_volume_matrix.py"), "--",
                        case, str(c_img), str(vdb), spp, res_x, res_y, volume_bounces],
                       cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, check=True)
    v_ms = float(re.search(r"render=([0-9.]+) ms", v_log.read_text()).group(1))
    c_ms = float(re.search(r": ([0-9.]+) ms ->", c_log.read_text()).group(1))
    cmp_out = subprocess.run([sys.executable, str(ROOT / "tests" / "compare_volume_images.py"),
                              str(c_img), str(v_img), "Cycles", "Vortex",
                              str(out_dir / f"cmp_{case}.png")],
                             cwd=ROOT, capture_output=True, text=True, check=True).stdout
    mae = float(re.search(r"MAE=([0-9.]+)", cmp_out).group(1))
    psnr = float(re.search(r"PSNR=([0-9.]+)", cmp_out).group(1))
    ssim = float(re.search(r"windowed_SSIM=([0-9.]+)", cmp_out).group(1))
    lum = float(re.search(r"lum_ratio=([0-9.]+)", cmp_out).group(1))
    rows.append((case, v_ms, c_ms, mae, psnr, ssim, lum))
    print(f"{case:16s} vortex={v_ms:8.1f}ms cycles={c_ms:8.1f}ms PSNR={psnr:5.2f}dB SSIM={ssim:.4f} lum_ratio={lum:.4f}")

report = out_dir / "REPORT.md"
with report.open("w") as f:
    f.write("# Vortex vs Cycles volume matrix\n\n")
    f.write(f"Resolution {res_x}x{res_y}, {spp} spp, volume bounces {volume_bounces}, AgX, OptiX denoise.\n")
    f.write("Cycles scenes are built via the Blender Python API using the Cycles Volume Coefficients node\n")
    f.write("with explicit scatter/absorption/emission coefficients (and the VDB `density` attribute for heterogeneous media).\n")
    f.write("Both engines use Blender 5.x AgX Base sRGB color management; the Cycles 1800 W point light matches\n")
    f.write("Vortex's 1800/(4 pi) W/sr intensity. Cycles adds one to its volume bounce limit internally, so the\n")
    f.write("same `volume_bounces` value allows the same number of volume scatter vertices in both engines.\n\n")
    f.write("| Case | Vortex ms | Cycles ms | MAE | PSNR (dB) | Windowed SSIM | Lum ratio Cycles/Vortex |\n")
    f.write("|---|---:|---:|---:|---:|---:|---:|\n")
    for case, v_ms, c_ms, mae, psnr, ssim, lum in rows:
        f.write(f"| {case} | {v_ms:.1f} | {c_ms:.1f} | {mae:.4f} | {psnr:.2f} | {ssim:.4f} | {lum:.4f} |\n")
print(f"report: {report}")
