#!/usr/bin/env python3
"""
gen_expect.py -- turn the Python golden models into in-sim expectations.

For every frame_NNNN_meta.json in --dir (written by gen_stimulus.py), run the
histogram model and the RLE blob model (with the RTL generics) and write:

  expect_NNNN.hex   one 32-bit hex word per line:
                      pixel_sum
                      hist[0] .. hist[255]
                      blob_count
                      7 words per blob (count, sum_x, sum_y, xmin, xmax, ymin, ymax),
                      blobs sorted by (ymin, xmin)
  frames.manifest   one line per frame: "<id> <width> <height> <threshold>"

The testbench (verif/tb_pkg.sv: golden / frame_db) reads both, so datapath
pass/fail is decided inside the simulation.

Usage:
  python gen_expect.py --dir <run dir> --max-blobs 32 --max-runs-per-row 32
"""

import argparse
import glob
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL_DIR = os.path.normpath(os.path.join(HERE, '..', '..', '..', 'blob_detect_rle', 'model'))
sys.path.insert(0, MODEL_DIR)

import blob_detect_rle_model as blob_model  # noqa: E402
import isp_hist_model as hist_model         # noqa: E402

FIELDS = ('count', 'sum_x', 'sum_y', 'xmin', 'xmax', 'ymin', 'ymax')
M32 = 0xFFFFFFFF


def main() -> None:
    ap = argparse.ArgumentParser(description='Write in-sim expectations from the Python goldens')
    ap.add_argument('--dir', required=True, help='directory with frame_NNNN.hex + _meta.json')
    blob_model.add_limit_args(ap)
    args = ap.parse_args()

    metas = sorted(glob.glob(os.path.join(args.dir, 'frame_*_meta.json')))
    if not metas:
        sys.exit(f'gen_expect: no frame_*_meta.json in {args.dir}')

    manifest = []
    for meta_path in metas:
        idx = os.path.basename(meta_path).split('_')[1]
        hex_path = os.path.join(args.dir, f'frame_{idx}.hex')
        with open(meta_path) as f:
            meta = json.load(f)
        w, h, thr = meta['width'], meta['height'], meta['threshold']

        hist = hist_model.run_hist_model(hex_path, w, h)
        blobs = blob_model.run_model(hex_path, w, h, thr,
                                     max_blobs=args.max_blobs,
                                     max_runs_per_row=args.max_runs_per_row)

        words = [hist['pixel_sum'] & M32]
        words += [b & M32 for b in hist['hist']]
        words.append(len(blobs))
        for b in blobs:
            words += [b[k] & M32 for k in FIELDS]

        with open(os.path.join(args.dir, f'expect_{idx}.hex'), 'w') as f:
            f.write(''.join(f'{x:08x}\n' for x in words))
        manifest.append(f'{int(idx)} {w} {h} {thr}')
        print(f'  [{idx}] {w}x{h} thr={thr}: {len(blobs)} blobs')

    with open(os.path.join(args.dir, 'frames.manifest'), 'w') as f:
        f.write('\n'.join(manifest) + '\n')


if __name__ == '__main__':
    main()
