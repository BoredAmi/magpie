"""Train the floor object network on the CPU.

  python data.py ~/magpie_data/train_a ~/magpie_data/val_apartment          # once per folder
  python train.py --train ~/magpie_data/train_a --val ~/magpie_data/val_apartment --out runs/first
The best epoch is chosen with the validation pictures; the test pictures are never read here.
"""
import argparse
import json
import time
from pathlib import Path

import cv2
import torch
from torch.nn import functional as F
from torch.utils.data import DataLoader

from data import IGNORE, FloorSet
from export import export
from model import CLASSES, FloorNet

WEIGHTS = torch.tensor([1.0, 4.0, 4.0, 4.0])       # objects cover less than 1 % of the pixels


def upsample(logits):
    return F.interpolate(logits, scale_factor=2, mode='bilinear', align_corners=False)


def loss_fn(logits, label):
    """Weighted cross entropy, plus Dice on 'some object' so that small ones count."""
    ce = F.cross_entropy(logits, label, WEIGHTS, ignore_index=IGNORE)
    valid = label != IGNORE
    p, t = (1 - logits.softmax(1)[:, 0]) * valid, ((label > 0) & valid).float()
    return ce + 1 - (2 * (p * t).sum() + 1) / (p.sum() + t.sum() + 1)


@torch.no_grad()
def validate(net, loader):
    """Intersection over union per class, over all unchanged validation pictures."""
    net.eval()
    hit, union = torch.zeros(4), torch.zeros(4)
    for x, y in loader:
        pred, valid = upsample(net(x)).argmax(1), y != IGNORE
        for k in range(4):
            a, b = (pred == k) & valid, (y == k) & valid
            hit[k] += (a & b).sum()
            union[k] += (a | b).sum()
    return (hit / union.clamp(min=1)).tolist()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--train', nargs='+', required=True)
    ap.add_argument('--val', nargs='+', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--epochs', type=int, default=16)
    ap.add_argument('--batch', type=int, default=8)
    ap.add_argument('--lr', type=float, default=2e-3)
    ap.add_argument('--workers', type=int, default=3)
    ap.add_argument('--seed', type=int, default=0)
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    torch.manual_seed(args.seed)
    folders = lambda names: [Path(f).expanduser() for f in names]      # noqa: E731
    train = DataLoader(FloorSet(folders(args.train)), args.batch, shuffle=True, num_workers=args.workers,
                       drop_last=True, persistent_workers=args.workers > 0,
                       worker_init_fn=lambda _: cv2.setNumThreads(1))
    val = DataLoader(FloorSet(folders(args.val), train=False), 4)
    net = FloorNet()
    encoder = [p for m in (net.s2, net.s4, net.s8, net.s16) for p in m.parameters()]
    decoder = [p for m in (net.up8, net.up4, net.up2, net.head) for p in m.parameters()]
    opt = torch.optim.AdamW([{'params': encoder}, {'params': decoder}], weight_decay=1e-4)
    plan = torch.optim.lr_scheduler.OneCycleLR(opt, [0.3 * args.lr, args.lr], args.epochs * len(train), pct_start=0.15)
    print(f'{len(train.dataset)} training pictures, {len(val.dataset)} validation pictures', flush=True)
    best, log = -1.0, []
    for epoch in range(args.epochs):
        net.train()
        t0, total = time.time(), 0.0
        for x, y in train:
            loss = loss_fn(upsample(net(x)), y)
            opt.zero_grad()
            loss.backward()
            torch.nn.utils.clip_grad_norm_(net.parameters(), 5.0)
            opt.step()
            plan.step()
            total += loss.item()
        iou = validate(net, val)
        score = sum(iou[1:]) / 3
        log.append({'epoch': epoch + 1, 'loss': round(total / len(train), 4),
                    'val_iou': {c: round(v, 4) for c, v in zip(CLASSES, iou)}, 'seconds': round(time.time() - t0)})
        print(json.dumps(log[-1]), flush=True)
        (out / 'log.json').write_text(json.dumps({'settings': vars(args), 'epochs': log}, indent=1))
        if score > best:
            best = score
            torch.save({'model': net.state_dict(), 'epoch': epoch + 1, 'val_iou': iou}, out / 'best.pt')
    net.load_state_dict(torch.load(out / 'best.pt')['model'])
    print(f'best mean IoU of the objects {best:.3f}; OpenCV differs by '
          f'{export(net, str(out / "floor_objects.onnx")):.1e}')


if __name__ == '__main__':
    main()
