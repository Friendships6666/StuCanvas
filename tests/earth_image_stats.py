import os
import numpy as np
from PIL import Image
from scipy import ndimage as ndi

ROOT = '/home/friendships666/StuCanvas-Reborn'
IMAGES = [
    'vortex_earth_optix_2k_start.png',
    'vortex_earth_optix_2k_mid.png',
    'vortex_earth_optix_2k_end.png',
    'vortex_earth_final2.png',
    'vortex_earth_2k.png',
    'blender_earth_2k.png',
    'exports/blender_compare/cycles_earth_scene_2k.png',
]


def load(path):
    im = Image.open(path).convert('RGB')
    return np.asarray(im, dtype=np.float32) / 255.0


def srgb_to_lin(c):
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)


def lum(c):
    return 0.2126 * c[..., 0] + 0.7152 * c[..., 1] + 0.0722 * c[..., 2]


def analyze(name):
    p = os.path.join(ROOT, name)
    if not os.path.exists(p):
        print('MISSING', name)
        return None
    c = load(p)
    h, w, _ = c.shape
    L = lum(c)
    out = {}
    out['size'] = (w, h)
    out['mean_rgb'] = c.reshape(-1, 3).mean(axis=0)
    out['mean_lum'] = float(L.mean())
    out['std_lum'] = float(L.std())
    out['p50_lum'] = float(np.median(L))
    out['p99_lum'] = float(np.percentile(L, 99))
    out['max_lum'] = float(L.max())
    out['frac_clip_ge_0.98'] = float((L >= 0.98).mean())
    out['frac_clip_all3_ge_0.98'] = float((c.min(axis=2) >= 0.98).mean())
    out['frac_black_le_0.02'] = float((L <= 0.02).mean())
    out['frac_nonbg_gt_0.06'] = float((L > 0.06).mean())

    # Earth silhouette: mask of pixels above background threshold, then largest blob fill
    mask = L > 0.06
    # find bounding disk: use center of mass of columns/rows extents near edge
    ys, xs = np.nonzero(mask)
    out['mask_bbox'] = (int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max()))
    # estimate disk center/radius from mask area & centroid
    cy, cx = float(ys.mean()), float(xs.mean())
    area = float(mask.sum())
    r_est = float(np.sqrt(area / np.pi))
    out['blob_centroid'] = (cx, cy)
    out['blob_area'] = area
    out['blob_r_eq'] = r_est

    # radial profile around estimated center, normalized by r_est
    yy, xx = np.mgrid[0:h, 0:w]
    rr = np.sqrt((xx - cx) ** 2 + (yy - cy) ** 2) / max(r_est, 1.0)

    def ring_stats(r0, r1):
        sel = (rr >= r0) & (rr < r1)
        if sel.sum() == 0:
            return None
        return {
            'n': int(sel.sum()),
            'mean': float(L[sel].mean()),
            'std': float(L[sel].std()),
            'p90': float(np.percentile(L[sel], 90)),
            'frac_gt_0.06': float((L[sel] > 0.06).mean()),
        }

    out['ring_disk_0_0.6'] = ring_stats(0.0, 0.6)
    out['ring_disk_0.6_0.9'] = ring_stats(0.6, 0.9)
    out['ring_limb_0.9_1.0'] = ring_stats(0.9, 1.0)
    out['ring_halo_1.0_1.05'] = ring_stats(1.0, 1.05)
    out['ring_halo_1.05_1.10'] = ring_stats(1.05, 1.10)
    out['ring_halo_1.10_1.20'] = ring_stats(1.10, 1.20)
    out['ring_outer_1.3_1.6'] = ring_stats(1.3, 1.6)

    # High-frequency noise: residual vs 3x3 gaussian (sigma=1)
    Lf = ndi.gaussian_filter(L, 1.0)
    resid = L - Lf
    # high pass strength normalized by local brightness (relative noise)
    def hf_stats(sel):
        if sel.sum() == 0:
            return None
        r = resid[sel]
        l = L[sel]
        return {
            'n': int(sel.sum()),
            'hf_std': float(r.std()),
            'hf_abs_mean': float(np.abs(r).mean()),
            'rel_hf': float(np.abs(r).mean() / max(l.mean(), 1e-6)),
            'lum_mean': float(l.mean()),
        }

    out['hf_halo'] = hf_stats((rr >= 1.0) & (rr < 1.10) & (L > 0.02))
    out['hf_disk'] = hf_stats((rr < 0.9) & (L > 0.02))
    out['hf_disk_bright'] = hf_stats((rr < 0.9) & (L > 0.15))
    out['hf_all_nonbg'] = hf_stats((L > 0.03))
    out['hf_all'] = hf_stats(np.ones_like(L, dtype=bool))

    # second-order: 5x5 blur residual
    Lf5 = ndi.gaussian_filter(L, 2.5)
    r5 = L - Lf5
    out['hf2_halo_std'] = float(r5[(rr >= 1.0) & (rr < 1.10) & (L > 0.02)].std()) if ((rr >= 1.0) & (rr < 1.10) & (L > 0.02)).sum() else None
    out['hf2_disk_std'] = float(r5[(rr < 0.9) & (L > 0.02)].std()) if ((rr < 0.9) & (L > 0.02)).sum() else None
    out['hf2_disk_bright_std'] = float(r5[(rr < 0.9) & (L > 0.15)].std()) if ((rr < 0.9) & (L > 0.15)).sum() else None

    # sharpness: mean gradient magnitude in bright disk
    gy, gx = np.gradient(L)
    gmag = np.sqrt(gx * gx + gy * gy)
    selb = (rr < 0.9) & (L > 0.15)
    out['grad_disk_bright_mean'] = float(gmag[selb].mean()) if selb.sum() else None
    out['grad_disk_bright_p90'] = float(np.percentile(gmag[selb], 90)) if selb.sum() else None
    # Laplacian variance (classic blur metric) on bright disk
    lap = ndi.laplace(L)
    out['lap_var_disk_bright'] = float(lap[selb].var()) if selb.sum() else None
    out['lap_var_halo'] = float(lap[(rr >= 1.0) & (rr < 1.10) & (L > 0.02)].var()) if ((rr >= 1.0) & (rr < 1.10) & (L > 0.02)).sum() else None

    # color of halo (in ring 1.0-1.08 above threshold)
    sel = (rr >= 1.0) & (rr < 1.08) & (L > 0.03)
    if sel.sum():
        out['halo_mean_rgb'] = c[sel].mean(axis=0)
    # color of bright disk
    if selb.sum():
        out['disk_bright_mean_rgb'] = c[selb].mean(axis=0)
    return out


def main():
    results = {}
    for name in IMAGES:
        out = analyze(name)
        if out is None:
            continue
        results[name] = out
        print('=' * 100)
        print(name, 'size', out['size'])
        print('  mean_lum %.4f std_lum %.4f p50 %.4f p99 %.4f max %.4f' % (
            out['mean_lum'], out['std_lum'], out['p50_lum'], out['p99_lum'], out['max_lum']))
        print('  mean_rgb', np.round(out['mean_rgb'], 4),
              'frac_clip(>=0.98) %.5f any-clip %.5f frac_black(<=0.02) %.4f frac_nonbg %.4f' % (
                  out['frac_clip_ge_0.98'], out['frac_clip_all3_ge_0.98'],
                  out['frac_black_le_0.02'], out['frac_nonbg_gt_0.06']))
        print('  blob centroid', tuple(round(v, 1) for v in out['blob_centroid']),
              'r_eq %.1f' % out['blob_r_eq'], 'bbox', out['mask_bbox'])
        for k in ('ring_disk_0_0.6', 'ring_disk_0.6_0.9', 'ring_limb_0.9_1.0',
                  'ring_halo_1.0_1.05', 'ring_halo_1.05_1.10', 'ring_halo_1.10_1.20', 'ring_outer_1.3_1.6'):
            r = out.get(k)
            if r:
                print('  %-20s n=%7d mean=%.4f std=%.4f p90=%.4f frac>0.06=%.3f' % (
                    k, r['n'], r['mean'], r['std'], r['p90'], r['frac_gt_0.06']))
            else:
                print('  %-20s None' % k)
        for k in ('hf_halo', 'hf_disk', 'hf_disk_bright', 'hf_all_nonbg', 'hf_all'):
            r = out.get(k)
            if r:
                print('  %-16s n=%7d lum_mean=%.4f hf_std=%.5f hf_absmean=%.5f rel_hf=%.4f' % (
                    k, r['n'], r['lum_mean'], r['hf_std'], r['hf_abs_mean'], r['rel_hf']))
        print('  hf2(sigma2.5) halo_std=%.5f disk_std=%.5f disk_bright_std=%.5f' % (
            out['hf2_halo_std'] or -1, out['hf2_disk_std'] or -1, out['hf2_disk_bright_std'] or -1))
        print('  grad_disk_bright mean=%.5f p90=%.5f lap_var_disk_bright=%.6f lap_var_halo=%.6f' % (
            out['grad_disk_bright_mean'] or -1, out['grad_disk_bright_p90'] or -1,
            out['lap_var_disk_bright'] or -1, out['lap_var_halo'] or -1))
        if 'halo_mean_rgb' in out:
            print('  halo_mean_rgb', np.round(out['halo_mean_rgb'], 4))
        if 'disk_bright_mean_rgb' in out:
            print('  disk_bright_mean_rgb', np.round(out['disk_bright_mean_rgb'], 4))

    # Reference diff between blender_earth_2k and cycles_earth_scene_2k
    a = load(os.path.join(ROOT, 'blender_earth_2k.png'))
    b = load(os.path.join(ROOT, 'exports/blender_compare/cycles_earth_scene_2k.png'))
    if a.shape == b.shape:
        d = np.abs(a - b)
        print('=' * 100)
        print('blender_earth_2k vs cycles_earth_scene_2k: RMSE %.5f MAE %.5f maxdiff %.4f frac_diff>0.02 %.5f' % (
            float(np.sqrt((d ** 2).mean())), float(d.mean()), float(d.max()), float((d.max(axis=2) > 0.02).mean())))
    # save results
    os.makedirs(os.path.join(ROOT, 'exports/earth_analysis'), exist_ok=True)
    import json
    with open(os.path.join(ROOT, 'exports/earth_analysis/image_stats.json'), 'w') as f:
        json.dump(results, f, indent=1, default=str)
    print('saved exports/earth_analysis/image_stats.json')


if __name__ == '__main__':
    main()
