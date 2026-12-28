"""Weights (.pt) -> ONNX file for the robot, and check that OpenCV computes the same.  python export.py best.pt out.onnx"""
import sys

import cv2
import numpy as np
import onnx
import torch

from model import FloorNet


def inline_shared_weights(path):
    """The exporter stores equal weights once and adds Identity nodes, which OpenCV 4.5 cannot read."""
    m = onnx.load(path)
    weights = {w.name: w for w in m.graph.initializer}
    for node in [n for n in m.graph.node if n.op_type == 'Identity' and n.input[0] in weights]:
        copy = onnx.TensorProto()
        copy.CopyFrom(weights[node.input[0]])
        copy.name = node.output[0]
        m.graph.initializer.append(copy)
        m.graph.node.remove(node)
    onnx.checker.check_model(m)
    onnx.save(m, path)


def export(net, path, size=(480, 640)):
    net.eval()
    x = torch.rand(1, 3, *size)
    torch.onnx.export(net, x, path, opset_version=11, input_names=['rgb'], output_names=['logits'], dynamo=False)
    inline_shared_weights(path)
    ocv = cv2.dnn.readNetFromONNX(path)
    ocv.setInput(x.numpy())
    with torch.no_grad():
        return float(np.abs(ocv.forward() - net(x).numpy()).max())


if __name__ == '__main__':
    net = FloorNet(pretrained=False)
    net.load_state_dict(torch.load(sys.argv[1], map_location='cpu')['model'])
    print(f'largest difference OpenCV - PyTorch: {export(net, sys.argv[2]):.2e}')
