"""Training pictures from the simulator, changed so much that the network cannot learn one room by heart.

prepare() turns a folder of generate_dataset into label images; FloorSet gives random crops. What is changed:
floor (new pattern with correct perspective), colours of walls and furniture, colour of every object, flat coloured
patches on the floor that are NOT objects, shadows, zoom, light, blur and noise. Irregular stone slabs are left out
on purpose: the test room (gallery) has them.
"""
import json
import sys
from pathlib import Path

import cv2
import numpy as np
import torch
from torch.utils.data import Dataset

PACKAGE = Path(__file__).resolve().parents[2] / 'ros2_ws' / 'src' / 'jgb_rover_objects'
sys.path.insert(0, str(PACKAGE))
from jgb_rover_objects.compare_detectors import pictures    # noqa: E402
from jgb_rover_objects.render_core import visible_masks     # noqa: E402

IGNORE = 255
MIN_PIXELS = 20            # smaller visible objects are neither object nor background for the training


def prepare(folder: Path):
    """labels/*.png (0 background, 1..3 class, 255 ignore) and geometry/*.npz (floor coordinates, object numbers)."""
    (folder / 'labels').mkdir(exist_ok=True)
    (folder / 'geometry').mkdir(exist_ok=True)
    for im, _, depth, cam, _, _, objects in pictures(folder):
        name = im['file_name'][:-4]
        if (folder / 'geometry' / f'{name}.npz').exists():
            continue
        label, number = np.zeros(depth.shape, np.uint8), np.zeros(depth.shape, np.uint8)
        for i, (o, (seen, full)) in enumerate(zip(objects, visible_masks(cam, objects, depth))):
            # Depth noise makes single pixels fail the visibility test: close such holes inside the outline.
            seen = cv2.morphologyEx(seen.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8)) > 0
            seen &= full
            if seen.sum() >= MIN_PIXELS:
                label[seen], number[seen] = o.cls.category_id, i + 1
                label[full & ~seen & (label == 0) & np.isnan(depth)] = IGNORE
            elif full.any():
                label[full & (label == 0)] = IGNORE
        with np.errstate(divide='ignore', invalid='ignore'):
            t = np.where(cam.dirs[..., 2] < -1e-3, -cam.t[2] / cam.dirs[..., 2], np.inf)
            # The simulated camera shows nothing nearer than 0.2-0.3 m; a real one shows floor there.
            blank = np.isnan(depth) & (t < 0.5)
            floor = (np.abs(depth - t) < 0.02 + 0.01 * t * t) | blank
        floor = (cv2.medianBlur(floor.astype(np.uint8), 7) > 0) & (number == 0)      # depth noise leaves speckles
        xy = np.where(np.isfinite(t) & (t < 12), t, 0)[..., None] * cam.dirs[..., :2] + cam.t[:2]
        cv2.imwrite(str(folder / 'labels' / f'{name}.png'), label)
        np.savez_compressed(folder / 'geometry' / f'{name}.npz', floor=floor, blank=blank, number=number,
                            xy=xy.astype(np.float32))


# ------------------------------------------------------------------------------------------------ random looks
def random_colour(rng):
    hsv = np.array([[[rng.integers(180), 255 * rng.random() ** 1.5, rng.uniform(30, 250)]]], np.uint8)
    return cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)[0, 0].astype(np.float32)


def planks(rng, n) -> np.ndarray:
    """Boards of slightly different colour with grain, dark gaps and joints at random places."""
    base, out = random_colour(rng), np.zeros((n, n, 3), np.float32)
    board = n // int(rng.choice([4, 6, 8, 12, 16]))
    gap, dark = int(rng.integers(1, max(2, board // 8) + 1)), rng.uniform(0.1, 0.8)
    grain, vary = rng.uniform(0, 0.12), rng.uniform(0.02, 0.3)
    for y in range(0, n, board):
        h = min(board, n - y)
        row = np.zeros((h, n, 3), np.float32)
        ends = np.sort(rng.choice(n, int(rng.integers(1, 4)), replace=False))
        for a, b in zip(ends, [*ends[1:], ends[0] + n]):
            row[:, np.arange(a, b) % n] = base * (1 + rng.uniform(-vary, vary)) * rng.uniform(0.93, 1.07, 3)
        row *= 1 + grain * cv2.resize(rng.normal(0, 1, (h, 8)).astype(np.float32), (n, h))[..., None]
        row[:gap] *= dark
        for a in ends:
            row[:, (a + np.arange(gap)) % n] *= dark
        out[y:y + h] = row
    return out.clip(0, 255)


def floor_pattern(rng, n=512) -> np.ndarray:
    """(n, n, 3) float picture that is repeated over the floor: planks, plain, carpet, tiles, stripes or speckles."""
    if rng.random() < 0.3:
        return planks(rng, n)
    a, b = random_colour(rng), random_colour(rng)
    b = a + (b - a) * rng.uniform(0.1, 1.0)
    mix = np.zeros((n, n), np.float32)
    for size in (4, 16, 64, 256):                                  # cloudy noise on every kind of floor
        mix += rng.random() * cv2.resize(rng.random((size, size)).astype(np.float32), (n, n))
    mix = (mix - mix.min()) / (np.ptp(mix) + 1e-6) * rng.uniform(0, 0.6)
    kind = rng.integers(5)
    if kind == 1:
        mix += rng.random((n, n)) * rng.uniform(0.1, 0.6)
    elif kind == 2:
        k, gap = int(rng.choice([2, 4, 8])), int(rng.integers(1, 8))
        i = np.arange(n) % (n // k)
        checks = (np.add.outer(np.arange(n) // (n // k), np.arange(n) // (n // k)) % 2) * rng.uniform(0, 0.5)
        mix += checks
        mix[i < gap] = 1
        mix[:, i < gap] = 1
    elif kind == 3:
        k = int(rng.choice([4, 8, 16, 32]))
        mix += ((np.arange(n) * k // n) % 2)[None, :] * rng.uniform(0.2, 0.8)
    elif kind == 4:
        spots = cv2.resize((rng.random((128, 128)) < rng.uniform(0.02, 0.2)).astype(np.float32), (n, n))
        mix = np.maximum(mix, spots)
    return a + (b - a) * mix.clip(0, 1)[..., None]


def blobs(rng, xy, floor, img):
    """Flat patches, tape and stains with the colours and sizes of real objects."""
    for _ in range(rng.integers(0, 7)):
        rows, cols = np.nonzero(floor)
        if not rows.size:
            return
        k = rng.integers(rows.size)
        d = xy - xy[rows[k], cols[k]]
        a = rng.uniform(0, np.pi)
        u, v = d[..., 0] * np.cos(a) + d[..., 1] * np.sin(a), d[..., 1] * np.cos(a) - d[..., 0] * np.sin(a)
        su, sv = rng.uniform(0.008, 0.12, 2)
        inside = (np.hypot(u / su, v / sv) < 1) if rng.random() < 0.5 else ((np.abs(u) < su) & (np.abs(v) < sv))
        m = inside & floor
        img[m] = (1 - (w := rng.uniform(0.4, 1))) * img[m] + w * random_colour(rng)


def shadows(rng, img, keep):
    H, W = keep.shape
    for _ in range(rng.integers(0, 3)):
        poly = (rng.random((rng.integers(3, 6), 2)) * [1.4 * W, 1.4 * H] - [0.2 * W, 0.2 * H]).astype(np.int32)
        m = np.zeros((H, W), np.float32)
        cv2.fillPoly(m, [cv2.convexHull(poly)], 1.0)
        m = cv2.GaussianBlur(m, (0, 0), rng.uniform(0.5, 8))
        img *= 1 - rng.uniform(0.2, 0.65) * m[..., None]


def contact_shadows(rng, img, floor, number):
    """Darker floor beside the objects, as under any real light."""
    if rng.random() < 0.6 and number.any():
        dx, dy = rng.integers(-6, 7), rng.integers(0, 5)
        m = cv2.warpAffine((number > 0).astype(np.float32), np.float32([[1, 0, dx], [0, 1, dy]]), number.shape[::-1])
        m = cv2.GaussianBlur(m, (0, 0), rng.uniform(0.7, 3)) * floor
        img *= 1 - rng.uniform(0.2, 0.7) * m[..., None]


class FloorSet(Dataset):
    def __init__(self, folders, crop=320, train=True, repeat=1):
        self.items = [(Path(f), p.stem) for f in folders for p in sorted((Path(f) / 'labels').glob('*.png'))] * repeat
        self.crop, self.train = crop, train

    def __len__(self):
        return len(self.items)

    def __getitem__(self, i):
        folder, name = self.items[i]
        img = cv2.imread(str(folder / 'images' / f'{name}.png'))
        label = cv2.imread(str(folder / 'labels' / f'{name}.png'), cv2.IMREAD_UNCHANGED)
        if self.train:
            rng = np.random.default_rng(int(torch.randint(2 ** 62, ()).item()))
            g = np.load(folder / 'geometry' / f'{name}.npz')
            img, label = self.change(rng, img.astype(np.float32), label, g['floor'], g['blank'], g['number'], g['xy'])
        x = torch.from_numpy(img[..., ::-1].astype(np.float32).transpose(2, 0, 1) / 255.0)
        return x, torch.from_numpy(label.astype(np.int64))

    def change(self, rng, img, label, floor, blank, number, xy):
        zoom, n = float(np.exp(rng.uniform(np.log(0.75), np.log(2.2)))), self.crop
        w = min(int(round(n / zoom)), *label.shape)
        H, W = label.shape
        rows, cols = np.nonzero((label > 0) & (label < IGNORE))
        if rows.size and rng.random() < 0.85:
            k = rng.integers(rows.size)
            r0, c0 = rows[k] - rng.integers(w), cols[k] - rng.integers(w)
        else:
            r0, c0 = rng.integers(H - w + 1), rng.integers(W - w + 1)
        r0, c0 = int(np.clip(r0, 0, H - w)), int(np.clip(c0, 0, W - w))
        cut = np.s_[r0:r0 + w, c0:c0 + w]                          # first, so that the rest has fewer pixels to change
        img, label, floor, blank, number, xy = (v[cut].copy() for v in (img, label, floor, blank, number, xy))

        rest = ~floor & (number == 0)
        light = img.mean(axis=2)
        if rng.random() < 0.85:
            if (floor & ~blank).any():
                light[blank] = np.median(light[floor & ~blank])
            shade = light / max(1.0, np.median(light[floor])) if floor.any() else light / 255
            size, turn = rng.uniform(0.4, 3.0), rng.uniform(0, np.pi)
            c, s = np.cos(turn), np.sin(turn)
            uv = (xy @ np.array([[c, -s], [s, c]], np.float32) + rng.uniform(0, 5, 2)) / size * 512
            pattern = floor_pattern(rng)
            # Far away one pixel covers many pattern pixels: take them from a blurred copy, like a real lens.
            near = cv2.remap(pattern.astype(np.float32), *(np.mod(uv, 512).astype(np.float32)[..., k] for k in (0, 1)),
                             cv2.INTER_LINEAR, borderMode=cv2.BORDER_WRAP)
            img[floor] = (near * shade[..., None])[floor]
            blobs(rng, xy, floor, img)
        if rng.random() < 0.7:                                     # walls and furniture: mix the colour channels
            m = rng.dirichlet(np.ones(3) * 0.7, 3).astype(np.float32) * rng.uniform(0.5, 1.3, (3, 1))
            img[rest] = img[rest] @ m.T
        for k in np.unique(number[number > 0]):
            if rng.random() < 0.6:                                 # new colour, same light and shade
                o = number == k
                v = img[o].max(axis=1)
                new = random_colour(rng)
                img[o] = (v / max(20.0, np.percentile(v, 90)))[:, None] * new
        contact_shadows(rng, img, floor, number)
        shadows(rng, img, number > 0)

        img = cv2.resize(img, (n, n), interpolation=cv2.INTER_LINEAR if n >= w else cv2.INTER_AREA)
        label = cv2.resize(label, (n, n), interpolation=cv2.INTER_NEAREST)
        if rng.random() < 0.5:
            img, label = img[:, ::-1], label[:, ::-1]

        img = img * rng.uniform(0.5, 1.4) * rng.uniform(0.85, 1.15, 3).astype(np.float32)   # exposure, white balance
        img = 255 * (img.clip(0, 255) / 255) ** rng.uniform(0.7, 1.4)
        if rng.random() < 0.5:
            img = cv2.GaussianBlur(img, (0, 0), rng.uniform(0.3, 1.4))
        img = img + rng.normal(0, rng.uniform(0, 9), img.shape)
        return img.clip(0, 255), label.copy()


if __name__ == '__main__':
    for f in sys.argv[1:]:
        prepare(Path(f).expanduser())
        print('prepared', f)
