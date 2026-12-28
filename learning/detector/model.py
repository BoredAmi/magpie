"""Small segmentation network: colour picture -> background | toy_block | marker_pen | ball for every second pixel.

Encoder: the first part of MobileNetV2 with ImageNet weights (torchvision, BSD licence). Decoder: three steps up with
skip connections, because a pen 2 m away is only 3 pixels thick. Only layers that OpenCV 4.5 (Ubuntu 22.04) can run.
"""
import torch
from torch import nn
from torch.nn import functional as F
from torchvision.models import MobileNet_V2_Weights, mobilenet_v2

CLASSES = ('background', 'toy_block', 'marker_pen', 'ball')


def conv(i, o, k=3, groups=1):
    return nn.Sequential(nn.Conv2d(i, o, k, padding=k // 2, groups=groups, bias=False), nn.BatchNorm2d(o), nn.ReLU())


class Up(nn.Module):
    def __init__(self, below, skip, out):
        super().__init__()
        self.mix = nn.Sequential(conv(below + skip, out, 1), conv(out, out, 3, groups=out), conv(out, out, 1))

    def forward(self, x, skip):
        x = F.interpolate(x, scale_factor=2, mode='nearest')
        return self.mix(torch.cat([x, skip], 1))


class FloorNet(nn.Module):
    """Input (N, 3, H, W) RGB 0..1, H and W multiples of 16. Output (N, 4, H/2, W/2) logits."""

    def __init__(self, pretrained=True):
        super().__init__()
        f = mobilenet_v2(weights=MobileNet_V2_Weights.IMAGENET1K_V2 if pretrained else None).features
        self.s2, self.s4, self.s8, self.s16 = f[:2], f[2:4], f[4:7], f[7:14]      # 16, 24, 32, 96 channels
        self.up8, self.up4, self.up2 = Up(96, 32, 64), Up(64, 24, 48), Up(48, 16, 32)
        self.head = nn.Conv2d(32, len(CLASSES), 1)
        self.register_buffer('mean', torch.tensor([0.485, 0.456, 0.406]).view(1, 3, 1, 1))
        self.register_buffer('std', torch.tensor([0.229, 0.224, 0.225]).view(1, 3, 1, 1))

    def forward(self, x):
        a = self.s2((x - self.mean) / self.std)
        b = self.s4(a)
        c = self.s8(b)
        x = self.up8(self.s16(c), c)
        return self.head(self.up2(self.up4(x, b), a))
