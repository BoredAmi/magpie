"""COCO instance annotations from boolean masks, no ROS imports."""
import cv2
import numpy as np

from jgb_rover_objects.objects_core import CLASSES

SCALE = 4          # masks are enlarged before tracing, otherwise outlines of tiny objects lose half a pixel per side


def polygons(mask: np.ndarray) -> list:
    """Outlines [[x0, y0, x1, y1, ...], ...] in pixels, where pixel c covers [c, c + 1)."""
    rows, cols = np.nonzero(mask)
    r0, c0 = rows.min(), cols.min()
    crop = mask[r0:rows.max() + 1, c0:cols.max() + 1].astype(np.uint8)
    big = np.pad(np.kron(crop, np.ones((SCALE, SCALE), np.uint8)), 1)
    out = []
    for c in cv2.findContours(big, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
        if len(c) >= 3:
            xy = (c[:, 0, :] - 1 + 0.5) / SCALE + [c0, r0]
            out.append(np.round(xy, 3).ravel().tolist())
    return out


class CocoWriter:
    def __init__(self, description: str):
        self.data = {
            'info': {'description': description}, 'licenses': [],
            'categories': [{'id': c.category_id, 'name': c.name, 'supercategory': 'object'}
                           for c in CLASSES.values()],
            'images': [], 'annotations': []}

    def add_image(self, file_name, width, height, **extra) -> int:
        self.data['images'].append({'id': len(self.data['images']) + 1, 'file_name': file_name,
                                    'width': width, 'height': height, **extra})
        return self.data['images'][-1]['id']

    def add_mask(self, image_id, category_id, mask, **extra):
        rows, cols = np.nonzero(mask)
        self.data['annotations'].append({
            'id': len(self.data['annotations']) + 1, 'image_id': image_id, 'category_id': category_id,
            'segmentation': polygons(mask), 'area': int(rows.size), 'iscrowd': 0,
            'bbox': [int(cols.min()), int(rows.min()), int(np.ptp(cols)) + 1, int(np.ptp(rows)) + 1], **extra})
