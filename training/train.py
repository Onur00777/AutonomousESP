"""Trains the cone network and writes it as int8 to firmware/LidarReceiver/ConeWeights.h.

python training/train.py test.bin train0.bin train1.bin ...   (files from features.cpp)
"""
import sys
import pathlib
import numpy as np
import torch

torch.manual_seed(1)
inputs, sizes = 12, (16, 8)


def load(name):
    rows = np.fromfile(name, "<f4").reshape(-1, inputs + 1)
    return torch.from_numpy(rows[:, :inputs].copy()), torch.from_numpy(rows[:, inputs].copy())


test_x, test_y = load(sys.argv[1])
parts = [load(name) for name in sys.argv[2:]]
x, y = torch.cat([p[0] for p in parts]), torch.cat([p[1] for p in parts])

net = torch.nn.Sequential(
    torch.nn.Linear(inputs, sizes[0]), torch.nn.ReLU(),
    torch.nn.Linear(sizes[0], sizes[1]), torch.nn.ReLU(), torch.nn.Linear(sizes[1], 1))
epochs, batch = 14, 4096
steps = epochs * (len(x) // batch)
optimizer = torch.optim.AdamW(net.parameters(), lr=6e-3, weight_decay=1e-4)
schedule = torch.optim.lr_scheduler.OneCycleLR(optimizer, 6e-3, total_steps=steps)
# Both classes count the same, so the output is the evidence of this one look.
loss = torch.nn.BCEWithLogitsLoss(pos_weight=(y == 0).sum() / (y == 1).sum())
for epoch in range(epochs):
    order = torch.randperm(len(x))
    for i in range(len(x) // batch):
        pick = order[i * batch:(i + 1) * batch]
        optimizer.zero_grad()
        value = loss(net(x[pick]).squeeze(1), y[pick])
        value.backward()
        optimizer.step()
        schedule.step()

layers = [layer for layer in net if isinstance(layer, torch.nn.Linear)]
with torch.no_grad():
    # Integer version: inputs in 1/64, activations with one scale per layer, weights with 7 bits.
    scale, code, a = 64.0, [], x[:200000]
    q = torch.round(test_x * scale).clamp(-127, 127)
    for k, layer in enumerate(layers):
        a = layer(a)
        weight_scale = 127 / layer.weight.abs().max()
        w = torch.round(layer.weight * weight_scale)
        b = torch.round(layer.bias * weight_scale * scale)
        total = q @ w.T + b
        if k < 2:
            a = torch.relu(a)
            out = 127 / torch.quantile(a.flatten()[:1000000], 0.9995)
        else:
            out = torch.tensor(16.0)  # Result in 1/16
        # Multiply by a 15 bit integer and shift instead of dividing
        shift = 15
        factor = float(out / (weight_scale * scale))
        while factor < 0.5 and shift < 30:
            factor *= 2
            shift += 1
        multiplier = round(factor * 32768)
        q = torch.floor((total.double() * multiplier + 2.0 ** (shift - 1)) / 2.0 ** shift).float()
        q = q.clamp(0, 127) if k < 2 else q
        code.append((w.int().numpy(), b.int().numpy(), multiplier, shift))
        scale = float(out)
    exact, integer = net(test_x).squeeze(1).numpy(), q.squeeze(1).numpy() / 16


def report(name, keep):
    cone = test_y.numpy() == 1
    print(f"{name:26s} cones kept {100 * keep[cone].mean():5.1f} %   others rejected {100 * (~keep[~cone]).mean():5.1f} %")


f = test_x.numpy()
print(len(x), "training clusters,", len(test_y), "test clusters,", sum(p.numel() for p in net.parameters()), "weights")
report("rule: size and roundness", (f[:, 2] < 0.6) & (f[:, 3] < 0.6) & (f[:, 9] < -0.4) & (f[:, 1] > -0.6))
report("network, float", exact > 0)
report("network, int8", integer > 0)
report("network, int8, careful", integer > -1.5)
for low, high in ((0, 5), (5, 8), (8, 11), (11, 15)):
    band = ((f[:, 0] + 1) * 7.5 >= low) & ((f[:, 0] + 1) * 7.5 < high)
    cone = test_y.numpy()[band] == 1
    keep = integer[band] > 0
    print(f"  {low:2d}-{high:2d} m: cones kept {100 * keep[cone].mean():5.1f} %, others rejected {100 * (~keep[~cone]).mean():5.1f} %")


def table(kind, name, values):
    rows = values.reshape(-1, values.shape[-1]) if values.ndim > 1 else values.reshape(1, -1)
    body = ",\n".join("  " + ("{" if values.ndim > 1 else "") + ", ".join(map(str, row)) + ("}" if values.ndim > 1 else "") for row in rows)
    shape = "".join(f"[{n}]" for n in values.shape)
    return f"static const {kind} {name}{shape} = {{\n{body}\n}};\n"


text = "#pragma once\n\n// Written by training/train.py. Do not edit.\n#include <stdint.h>\n\nnamespace cone_net {\n"
for k, (w, b, multiplier, shift) in enumerate(code):
    text += table("int8_t", f"weight{k}", w) + table("int32_t", f"bias{k}", b)
    text += f"static const int32_t multiplier{k} = {multiplier};\nstatic const int shift{k} = {shift};\n"
text += "}  // namespace cone_net\n"
target = pathlib.Path(__file__).parent.parent / "firmware/LidarReceiver/ConeWeights.h"
target.write_text(text, encoding="utf8", newline="\n")
# Some test clusters with the results of the integer network, for tests/cone_net.cpp
np.concatenate([test_x[:200].numpy(), (integer[:200] * 16)[:, None]], 1).astype("<f4").tofile(target.parent.parent.parent / "training/check.bin")
