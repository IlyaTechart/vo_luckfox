"""Сборка двухвходовой модели для проверки корреляции на RV1106."""

import sys
import numpy as np
import onnx
from onnx import helper as h, TensorProto as T
from rknn.api import RKNN

mode = sys.argv[1]
if mode not in ("direct", "dot"):
    raise SystemExit("Укажите direct или dot")
if mode == "direct":
    shapes = [[1, 1, 180, 320], [1, 1, 90, 160]]
    nodes = [
        h.make_node("Conv", ["image", "pattern"], ["score"], kernel_shape=[90, 160])
    ]
    output = [1, 1, 91, 161]
    constants = []
elif mode == "dot":
    # В один вход укладываются восемь окон 160×90 одно под другим.
    shapes = [[1, 1, 720, 160]] * 2
    nodes = [
        h.make_node("Mul", ["image", "pattern"], ["products"]),
        h.make_node(
            "AveragePool", ["products"], ["score"], kernel_shape=[5, 8], strides=[5, 8]
        ),
    ]
    output = [1, 1, 144, 20]
    constants = []
names = ["image", "pattern"]
graph = h.make_graph(
    nodes,
    mode,
    [h.make_tensor_value_info(n, T.FLOAT, s) for n, s in zip(names, shapes)],
    [h.make_tensor_value_info("score", T.FLOAT, output)],
    constants,
)
model = h.make_model(graph, opset_imports=[h.make_opsetid("", 13)], ir_version=8)
onnx.save(model, mode + ".onnx")
rng = np.random.default_rng(7)
with open(mode + ".txt", "w") as f:
    for i in range(12):
        paths = []
        for j, s in enumerate(shapes):
            x = rng.uniform(-1, 1, s).astype("float32")
            if j and i % 3 == 0 and mode == "dot":
                x = last.copy()
            # Крайние значения задают диапазон средних произведений при квантовании.
            if mode == "dot" and i in (0, 1):
                x.fill(-1.0 if j and i == 0 else 1.0)
            last = x
            path = f"{mode}-{i}-{j}.npy"
            np.save(path, x)
            paths.append(path)
        print(*paths, file=f)
r = RKNN(verbose=False)
assert r.config(target_platform="rv1106") == 0
assert r.load_onnx(model=mode + ".onnx") == 0
assert r.build(do_quantization=True, dataset=mode + ".txt") == 0
assert r.export_rknn(mode + ".rknn") == 0
