"""
gen_stimulus.py — Generate test frames for blob_detect_grid IP.

Outputs:
  frame_NNNN.hex       32-bit words, one per line (%08x), pixels packed LSB-first.
                       Padded to a multiple of 4 pixels with zeros.
  frame_NNNN_meta.json {width, height, threshold, seed, num_blobs, blob_centers, blob_radii}

Usage:
  python gen_stimulus.py --width 1280 --height 800 --num-blobs 8 --seed 42 \
                         --threshold 128 --output-dir ./test_data/
"""

import argparse
import json
import os
import struct

import numpy as np


def make_circular_blob_frame(width: int, height: int, num_blobs: int, seed: int,
                              r_min: int = 5, r_max: int = 15,
                              foreground: int = 255) -> tuple[np.ndarray, list, list]:
    """Return (frame_uint8, blob_centers, blob_radii). Frame starts all-black."""
    rng = np.random.default_rng(seed)
    frame = np.zeros((height, width), dtype=np.uint8)
    centers = []
    radii = []

    for _ in range(num_blobs):
        r = int(rng.integers(r_min, r_max + 1))
        cx = int(rng.integers(r, width - r))
        cy = int(rng.integers(r, height - r))
        # Rasterize circle — set pixels within radius
        ys, xs = np.ogrid[:height, :width]
        mask = (xs - cx) ** 2 + (ys - cy) ** 2 <= r * r
        frame[mask] = foreground
        centers.append([cx, cy])
        radii.append(r)

    return frame, centers, radii


def frame_to_hex_words(frame: np.ndarray) -> list[int]:
    """
    Flatten frame in raster order, pack 4 pixels per 32-bit word (LSB-first),
    pad last word with zeros if needed.
    """
    flat = frame.flatten().tolist()
    # Pad to multiple of 4
    rem = len(flat) % 4
    if rem:
        flat.extend([0] * (4 - rem))
    words = []
    for i in range(0, len(flat), 4):
        w = (flat[i] & 0xFF) | ((flat[i+1] & 0xFF) << 8) | \
            ((flat[i+2] & 0xFF) << 16) | ((flat[i+3] & 0xFF) << 24)
        words.append(w)
    return words


def write_hex(path: str, words: list[int]) -> None:
    with open(path, 'w') as f:
        for w in words:
            f.write(f'{w:08x}\n')


def write_meta(path: str, meta: dict) -> None:
    with open(path, 'w') as f:
        json.dump(meta, f, indent=2)


def generate_test_cases(output_dir: str, threshold: int = 128) -> None:
    os.makedirs(output_dir, exist_ok=True)

    cases = [
        # (idx, width, height, frame_fn_or_mode, seed, num_blobs, description)
        (0, 1280,  800, 'blobs',   42,  8,  '1280x800, 8 random circular blobs radius 5-15'),
        (1, 1280,  720, 'blobs',   43,  5,  '1280x720, 5 random blobs'),
        (2,  640,  400, 'blobs',   44, 10,  '640x400, 10 random blobs'),
        (3, 1280,  800, 'black',    0,  0,  '1280x800, all-black (no blobs)'),
        (4, 1280,  800, 'white',    0,  1,  '1280x800, all-white (one giant blob)'),
        (5,  640,  400, 'single',   0,  1,  '640x400, single pixel blob at (100,100)'),
        (6, 1280,  800, 'near',    45,  2,  '1280x800, two blobs nearly touching (gap=2)'),
        (7, 1280,  800, 'overlap', 46,  2,  '1280x800, two blobs overlapping (should merge)'),
        # 640x400 cases distinct from each other (different seeds/blob counts) for
        # mocap_wrapper's double-buffer / race-condition tests (Group C): each must
        # have a different histogram AND a different blob table so a test can prove
        # the RTL published the correct frame's data, not a stale/adjacent one.
        (10, 640,  400, 'blobs',  100,  3,  '640x400, 3 random blobs (race test A)'),
        (11, 640,  400, 'blobs',  101,  7,  '640x400, 7 random blobs (race test B)'),
        (12, 640,  400, 'blobs',  102, 12,  '640x400, 12 random blobs (race test C)'),
        # Directed shapes for known/suspected RTL bugs and limits
        # (agents/INVESTIGATION_blob_detect_rle_review.md). The model is the spec.
        (20, 640,  400, 'comb',     0,  2,  '640x400, two combs: one run bridging 3 and 5 teeth (lost merge)'),
        (21, 640,  400, 'corner',   0,  2,  '640x400, last-row right-edge run + bottom-right block (last-row drop)'),
        (22, 640,  400, 'lastbeat', 0, 15,  '640x400, 3 runs closing in the last beat of a row (3rd run drop)'),
        (23, 640,  400, 'dense',    0,  1,  '640x400, two 40-run rows under a full row (MAX_RUNS_PER_ROW cap)'),
        (24, 640,  400, 'dots',     0, 70,  '640x400, 70 isolated dots (MAX_BLOBS overflow)'),
    ]

    for idx, width, height, mode, seed, num_blobs, desc in cases:
        hex_path  = os.path.join(output_dir, f'frame_{idx:04d}.hex')
        meta_path = os.path.join(output_dir, f'frame_{idx:04d}_meta.json')

        blob_centers: list = []
        blob_radii:   list = []

        if mode == 'blobs':
            frame, blob_centers, blob_radii = make_circular_blob_frame(
                width, height, num_blobs, seed)

        elif mode == 'black':
            frame = np.zeros((height, width), dtype=np.uint8)

        elif mode == 'white':
            frame = np.full((height, width), 255, dtype=np.uint8)
            blob_centers = [[width // 2, height // 2]]
            blob_radii   = [min(width, height) // 2]

        elif mode == 'single':
            frame = np.zeros((height, width), dtype=np.uint8)
            cx, cy = 100, 100
            frame[cy, cx] = 255
            blob_centers = [[cx, cy]]
            blob_radii   = [0]

        elif mode == 'near':
            # Two blobs with gap of 2 pixels between their edges
            r = 20
            cx1 = width  // 4
            cx2 = cx1 + 2 * r + 2          # gap = 2
            cy  = height // 2
            frame = np.zeros((height, width), dtype=np.uint8)
            for cx in [cx1, cx2]:
                ys, xs = np.ogrid[:height, :width]
                mask = (xs - cx) ** 2 + (ys - cy) ** 2 <= r * r
                frame[mask] = 255
            blob_centers = [[cx1, cy], [cx2, cy]]
            blob_radii   = [r, r]

        elif mode == 'overlap':
            # Two blobs whose circles overlap — pixels merge, model treats as one connected region
            r = 25
            cx1 = width  // 2 - 20
            cx2 = width  // 2 + 20
            cy  = height // 2
            frame = np.zeros((height, width), dtype=np.uint8)
            for cx in [cx1, cx2]:
                ys, xs = np.ogrid[:height, :width]
                mask = (xs - cx) ** 2 + (ys - cy) ** 2 <= r * r
                frame[mask] = 255
            blob_centers = [[cx1, cy], [cx2, cy]]
            blob_radii   = [r, r]

        elif mode == 'comb':
            # Vertical teeth (each its own label) joined by one bar on the row
            # below: that single run overlaps every tooth -> needs N-1 merges.
            frame = np.zeros((height, width), dtype=np.uint8)
            for x0, teeth in ((100, 3), (300, 5)):
                for t in range(teeth):
                    frame[50:100, x0 + 20 * t: x0 + 20 * t + 5] = 255
                frame[100:104, x0: x0 + 20 * (teeth - 1) + 5] = 255
                blob_centers.append([x0 + 10 * (teeth - 1), 75])
                blob_radii.append(10 * teeth)

        elif mode == 'corner':
            # A run on the very last row ending at the right edge, plus a block
            # filling the bottom-right corner (last rows, last columns).
            frame = np.zeros((height, width), dtype=np.uint8)
            frame[height - 1, 200:260] = 255
            frame[height - 10:, width - 20:] = 255
            blob_centers = [[230, height - 1], [width - 10, height - 5]]
            blob_radii   = [30, 10]

        elif mode == 'lastbeat':
            # Pixels 634..639 = 1 1 0 1 0 1: in the last 4-px beat (636..639) a run
            # from the previous beat closes, a 1-px run closes, and a 1-px run is
            # flushed at end of row -> 3 runs out of one beat. Rows 4 apart so
            # each row's runs stay separate blobs.
            frame = np.zeros((height, width), dtype=np.uint8)
            for r in range(20, 20 + 4 * (num_blobs // 3), 4):
                frame[r, [width - 6, width - 5, width - 3, width - 1]] = 255
                blob_centers += [[width - 6, r], [width - 3, r], [width - 1, r]]
                blob_radii   += [1, 0, 0]

        elif mode == 'dense':
            # Full row 99 (one label), row 100: 40 runs (2 px on, 14 off) that all
            # inherit that label (no merges, no new IDs), row 101: the same 40
            # runs, each connecting 1:1 to the run above. With
            # MAX_RUNS_PER_ROW=32 only 31 of row 100's runs are kept, so runs
            # 31..39 of row 101 start new blobs: 1 + 9 blobs; at 64 it's 1 blob.
            # (Avoids runs bridging 3+ labels and blob-ID overflow.)
            frame = np.zeros((height, width), dtype=np.uint8)
            frame[99, :] = 255
            for k in range(40):
                frame[100:102, 16 * k: 16 * k + 2] = 255
            blob_centers = [[width // 2, 100]]
            blob_radii   = [width // 2]

        elif mode == 'dots':
            # num_blobs isolated single pixels on a grid -> blob-ID overflow
            frame = np.zeros((height, width), dtype=np.uint8)
            for k in range(num_blobs):
                cx, cy = 20 + 60 * (k % 10), 20 + 50 * (k // 10)
                frame[cy, cx] = 255
                blob_centers.append([cx, cy])
                blob_radii.append(0)

        else:
            raise ValueError(f'Unknown mode: {mode}')

        words = frame_to_hex_words(frame)
        write_hex(hex_path, words)

        meta = {
            'width':       width,
            'height':      height,
            'threshold':   threshold,
            'seed':        seed,
            'num_blobs':   num_blobs,
            'blob_centers': blob_centers,
            'blob_radii':   blob_radii,
            'description':  desc,
        }
        write_meta(meta_path, meta)
        print(f'  [{idx:04d}] {desc}  -> {hex_path}')


def main() -> None:
    parser = argparse.ArgumentParser(description='Generate blob-detect test stimulus')
    parser.add_argument('--width',      type=int, default=1280)
    parser.add_argument('--height',     type=int, default=800)
    parser.add_argument('--num-blobs',  type=int, default=8)
    parser.add_argument('--seed',       type=int, default=42)
    parser.add_argument('--threshold',  type=int, default=128)
    parser.add_argument('--output-dir', type=str, default='./test_data/')
    args = parser.parse_args()

    print(f'Generating fixed test suite in {args.output_dir} ...')
    generate_test_cases(args.output_dir, threshold=args.threshold)
    print('Done.')


if __name__ == '__main__':
    main()
