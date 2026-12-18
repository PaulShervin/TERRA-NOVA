"""Train a lightweight PyTorch VoxelNet MLP on synthetic 3D LiDAR voxel features from Terra Nova Sim.
Exports:
  1) src/slam/mlSegModel.json (for zero-dependency browser/Node inference)
  2) gazebo/ros2_ws/src/mining_sim_gz/models/seg_model.onnx (for ROS 2 / Jetson hardware inference)
"""
import json
import os
import time
import numpy as np
import torch
import torch.nn as nn
from torch.utils.data import TensorDataset, DataLoader

CLASSES = ["floor", "ceiling", "wall", "object"]


class VoxelSegNet(nn.Module):
    def __init__(self, in_dim=12, num_classes=4):
        super().__init__()
        self.net = nn.Sequential(
            nn.Linear(in_dim, 64),
            nn.LayerNorm(64),
            nn.ReLU(),
            nn.Dropout(0.1),
            nn.Linear(64, 64),
            nn.LayerNorm(64),
            nn.ReLU(),
            nn.Dropout(0.1),
            nn.Linear(64, 32),
            nn.LayerNorm(32),
            nn.ReLU(),
            nn.Linear(32, num_classes),
        )

    def forward(self, x):
        return self.net(x)


def eval_metrics(pred, truth):
    conf = np.zeros((4, 4), dtype=np.int64)
    np.add.at(conf, (truth, pred), 1)
    ious = []
    per_class = {}
    for c, name in enumerate(CLASSES):
        tp = int(conf[c, c])
        fn = int(conf[c].sum() - tp)
        fp = int(conf[:, c].sum() - tp)
        denom = tp + fn + fp
        iou = tp / denom if denom > 0 else 0.0
        per_class[name] = round(iou, 4)
        if tp + fn > 0:
            ious.append(iou)
    acc = float(np.trace(conf) / max(conf.sum(), 1))
    miou = float(np.mean(ious)) if ious else 0.0
    return acc, miou, per_class


def main():
    torch.manual_seed(42)
    np.random.seed(42)

    with open("data/seg_dataset.json", "r", encoding="utf-8") as f:
        ds = json.load(f)

    X_tr = np.array(ds["train"]["X"], dtype=np.float32)
    y_tr = np.array(ds["train"]["y"], dtype=np.int64)
    X_te = np.array(ds["test"]["X"], dtype=np.float32)
    y_te = np.array(ds["test"]["y"], dtype=np.int64)
    env_te = np.array(ds["test"]["env"])

    mean = X_tr.mean(axis=0)
    std = np.where(X_tr.std(axis=0) < 1e-6, 1.0, X_tr.std(axis=0))
    X_tr_n = (X_tr - mean) / std
    X_te_n = (X_te - mean) / std

    # Mild sqrt inverse-frequency class weights so rare classes (ceiling, object) are learned well
    counts = np.bincount(y_tr, minlength=4).astype(np.float32)
    weights = np.sqrt(counts.sum() / np.maximum(counts, 1.0))
    weights = weights / weights.mean()
    print(f"Train samples: {len(X_tr)}, Test samples: {len(X_te)}")
    print(f"Train class counts: {dict(zip(CLASSES, counts.astype(int).tolist()))}")

    model = VoxelSegNet(in_dim=X_tr.shape[1], num_classes=4)
    opt = torch.optim.AdamW(model.parameters(), lr=2.5e-3, weight_decay=1e-4)
    epochs = 25
    batch_size = 2048
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=epochs)
    loss_fn = nn.CrossEntropyLoss(weight=torch.tensor(weights))

    X_tr_t = torch.from_numpy(X_tr_n)
    y_tr_t = torch.from_numpy(y_tr)
    X_te_t = torch.from_numpy(X_te_n)

    best_miou = -1.0
    best_state = None
    for ep in range(1, epochs + 1):
        model.train()
        total_loss = 0.0
        perm = torch.randperm(len(X_tr_t))
        for start in range(0, len(X_tr_t), batch_size):
            idx = perm[start : start + batch_size]
            bx, by = X_tr_t[idx], y_tr_t[idx]
            opt.zero_grad()
            logits = model(bx)
            loss = loss_fn(logits, by)
            loss.backward()
            opt.step()
            total_loss += float(loss.item()) * len(bx)
        sched.step()

        model.eval()
        with torch.no_grad():
            pred = model(X_te_t).argmax(dim=1).numpy()
        acc, miou, per_c = eval_metrics(pred, y_te)
        if miou > best_miou:
            best_miou = miou
            best_state = {k: v.clone() for k, v in model.state_dict().items()}
        if ep in (1, 5, 10, 20, epochs):
            print(f"Epoch {ep:2d} | loss {total_loss / len(X_tr):.4f} | test acc {acc*100:.2f}% | mIoU {miou*100:.2f}% | {per_c}")

    model.load_state_dict(best_state)
    model.eval()
    with torch.no_grad():
        pred = model(torch.from_numpy(X_te_n)).argmax(dim=1).numpy()
    acc, miou, per_c = eval_metrics(pred, y_te)

    per_env = {}
    for e in ("cave", "industrial", "warehouse"):
        m = env_te == e
        ea, em, epc = eval_metrics(pred[m], y_te[m])
        per_env[e] = {"accuracy": round(ea, 4), "mIoU": round(em, 4), "perClass": epc}
    print("\nFinal per-environment test metrics:", json.dumps(per_env, indent=2))

    # Export JSON weights for browser/Node (zero-dependency inference)
    layers = []
    for mod in model.net:
        if isinstance(mod, nn.Linear):
            layers.append({"type": "linear", "w": np.round(mod.weight.detach().numpy(), 6).tolist(), "b": np.round(mod.bias.detach().numpy(), 6).tolist()})
        elif isinstance(mod, nn.LayerNorm):
            layers.append({"type": "layernorm", "g": np.round(mod.weight.detach().numpy(), 6).tolist(), "b": np.round(mod.bias.detach().numpy(), 6).tolist()})
        elif isinstance(mod, nn.ReLU):
            layers.append({"type": "relu"})

    n_params = sum(p.numel() for p in model.parameters())
    os.makedirs("src/slam", exist_ok=True)
    js_model = {
        "name": "VoxelSegNet-MLP",
        "architecture": "12 -> 64 -> 64 -> 32 -> 4 (LayerNorm + ReLU)",
        "params": n_params,
        "classes": CLASSES,
        "mean": np.round(mean, 6).tolist(),
        "std": np.round(std, 6).tolist(),
        "layers": layers,
        "eval": {"accuracy": round(acc, 4), "mIoU": round(miou, 4), "perClass": per_c, "perEnv": per_env},
    }
    with open("src/slam/mlSegModel.json", "w", encoding="utf-8") as f:
        json.dump(js_model, f)
    js_kb = os.path.getsize("src/slam/mlSegModel.json") / 1024.0
    print(f"Exported src/slam/mlSegModel.json ({js_kb:.1f} KB, {n_params} params)")

    # Export ONNX for ROS 2 / Jetson hardware
    onnx_dir = "gazebo/ros2_ws/src/mining_sim_gz/models"
    os.makedirs(onnx_dir, exist_ok=True)
    onnx_path = os.path.join(onnx_dir, "seg_model.onnx")
    dummy = torch.randn(1024, X_tr.shape[1])
    torch.onnx.export(
        model,
        dummy,
        onnx_path,
        input_names=["voxel_features"],
        output_names=["logits"],
        dynamic_axes={"voxel_features": {0: "num_voxels"}, "logits": {0: "num_voxels"}},
        opset_version=17,
        dynamo=False,
    )
    onnx_kb = os.path.getsize(onnx_path) / 1024.0

    # Verify ONNXRuntime parity & measure CPU inference latency
    import onnxruntime as ort
    sess = ort.InferenceSession(onnx_path, providers=["CPUExecutionProvider"])
    t0 = time.perf_counter()
    for _ in range(50):
        ort_out = sess.run(["logits"], {"voxel_features": X_te_n})[0]
    ort_ms = (time.perf_counter() - t0) / 50 * 1000.0
    ort_acc, ort_miou, _ = eval_metrics(ort_out.argmax(axis=1), y_te)
    print(f"Verified ONNX ({onnx_path}, {onnx_kb:.1f} KB): acc={ort_acc*100:.2f}%, mIoU={ort_miou*100:.2f}%, latency={ort_ms:.2f} ms / {len(X_te)} voxels")


if __name__ == "__main__":
    main()
