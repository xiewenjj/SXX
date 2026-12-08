from __future__ import annotations

import argparse
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

import torch
from torch.utils.data import DataLoader

from app.core.baselines import PolygonDataset, build_maskrcnn, checkpoint_metadata


def collate_detection(batch):
    return tuple(zip(*batch))


def torch_device(value: str) -> str:
    value = str(value or "cpu").strip()
    return f"cuda:{value}" if value.isdigit() else value


def mean_iou_from_semantic(model, loader, device):
    model.eval()
    confusion = torch.zeros((6, 6), dtype=torch.int64)
    with torch.no_grad():
        for images, masks in loader:
            prediction = model(images.to(device)).argmax(1).cpu()
            truth = masks.cpu()
            encoded = (truth.reshape(-1) * 6 + prediction.reshape(-1)).long()
            confusion += torch.bincount(encoded, minlength=36).reshape(6, 6)
    ious = []
    for class_id in range(1, 6):
        tp = int(confusion[class_id, class_id])
        union = int(confusion[class_id, :].sum() + confusion[:, class_id].sum() - tp)
        if union:
            ious.append(tp / union)
    return float(sum(ious) / len(ious)) if ious else 0.0


def train_unetpp(args):
    from app.core.baselines import UnetPlusPlus
    train_set = PolygonDataset.semantic(args.data, "train", args.imgsz, augment=True)
    val_set = PolygonDataset.semantic(args.data, "val", args.imgsz, augment=False)
    if len(train_set) == 0 or len(val_set) == 0:
        raise RuntimeError("训练集和验证集都必须包含至少一张已标注图像。")
    train_loader = DataLoader(train_set, batch_size=args.batch, shuffle=True, num_workers=args.workers)
    val_loader = DataLoader(val_set, batch_size=args.batch, shuffle=False, num_workers=args.workers)
    device = torch_device(args.device)
    model = UnetPlusPlus(in_channels=3, num_classes=6, base_channels=args.base_channels).to(device)
    optimizer = torch.optim.AdamW(model.parameters(), lr=args.lr, weight_decay=1e-4)
    criterion = torch.nn.CrossEntropyLoss()
    best_miou = -1.0
    output = Path(args.output) / "unetpp"
    output.mkdir(parents=True, exist_ok=True)
    for epoch in range(1, args.epochs + 1):
        model.train(); train_loss = 0.0
        for images, masks in train_loader:
            images, masks = images.to(device), masks.to(device)
            optimizer.zero_grad(set_to_none=True)
            logits = model(images)
            loss = criterion(logits, masks)
            loss.backward(); optimizer.step()
            train_loss += float(loss.item())
        train_loss /= max(1, len(train_loader))
        val_miou = mean_iou_from_semantic(model, val_loader, device)
        print(f"[U-Net++] Epoch {epoch}/{args.epochs} | train_loss={train_loss:.5f} | val_mIoU={val_miou:.5f}", flush=True)
        if val_miou > best_miou:
            best_miou = val_miou
            torch.save(checkpoint_metadata("unetpp", args.imgsz, model.state_dict()) | {"base_channels": args.base_channels, "validation_mIoU": best_miou}, output / "best.pth")
    print(f"验证集 mIoU 最优权重：{(output / 'best.pth').resolve()}")


def validate_maskrcnn(model, loader, device):
    model.eval()
    totals = {class_id: {"tp": 0, "fp": 0, "fn": 0, "support": 0} for class_id in range(1, 6)}
    with torch.no_grad():
        for images, targets in loader:
            outputs = model([image.to(device) for image in images])
            for output, target in zip(outputs, targets):
                height, width = target["masks"].shape[-2:]
                for class_id in range(1, 6):
                    gt = torch.zeros((height, width), dtype=torch.bool)
                    if len(target["labels"]):
                        selected = target["labels"] == class_id
                        if selected.any():
                            gt = (target["masks"][selected].bool().any(0))
                    pred = torch.zeros((height, width), dtype=torch.bool)
                    if len(output["labels"]):
                        selected = (output["labels"].cpu() == class_id) & (output["scores"].cpu() >= 0.25)
                        if selected.any():
                            pred = (output["masks"][selected.to(output["masks"].device), 0].cpu() >= 0.5).any(0)
                    totals[class_id]["tp"] += int((pred & gt).sum())
                    totals[class_id]["fp"] += int((pred & ~gt).sum())
                    totals[class_id]["fn"] += int((~pred & gt).sum())
                    totals[class_id]["support"] += int(gt.sum())
    values = []
    for counts in totals.values():
        union = counts["tp"] + counts["fp"] + counts["fn"]
        if union and counts["support"]:
            values.append(counts["tp"] / union)
    return float(sum(values) / len(values)) if values else 0.0


def train_maskrcnn(args):
    train_set = PolygonDataset.instance(args.data, "train", args.imgsz)
    val_set = PolygonDataset.instance(args.data, "val", args.imgsz)
    if len(train_set) == 0 or len(val_set) == 0:
        raise RuntimeError("训练集和验证集都必须包含至少一张已标注图像。")
    train_loader = DataLoader(train_set, batch_size=args.batch, shuffle=True, num_workers=args.workers, collate_fn=collate_detection)
    val_loader = DataLoader(val_set, batch_size=1, shuffle=False, num_workers=args.workers, collate_fn=collate_detection)
    device = torch_device(args.device)
    model = build_maskrcnn(num_classes=6, pretrained_backbone=args.pretrained_backbone).to(device)
    optimizer = torch.optim.SGD([p for p in model.parameters() if p.requires_grad], lr=args.lr, momentum=0.9, weight_decay=0.0005)
    scheduler = torch.optim.lr_scheduler.StepLR(optimizer, step_size=max(1, args.epochs // 3), gamma=0.1)
    best_miou = -1.0
    output = Path(args.output) / "maskrcnn"
    output.mkdir(parents=True, exist_ok=True)
    for epoch in range(1, args.epochs + 1):
        model.train(); running = 0.0
        for images, targets in train_loader:
            images = [image.to(device) for image in images]
            targets = [{key: value.to(device) for key, value in target.items()} for target in targets]
            loss_dict = model(images, targets)
            loss = sum(loss_dict.values())
            optimizer.zero_grad(set_to_none=True); loss.backward(); optimizer.step()
            running += float(loss.item())
        scheduler.step()
        epoch_loss = running / max(1, len(train_loader))
        val_miou = validate_maskrcnn(model, val_loader, device)
        print(f"[Mask R-CNN] Epoch {epoch}/{args.epochs} | train_loss={epoch_loss:.5f} | val_mIoU={val_miou:.5f}", flush=True)
        if val_miou > best_miou:
            best_miou = val_miou
            torch.save(checkpoint_metadata("maskrcnn", args.imgsz, model.state_dict()) | {"validation_mIoU": best_miou}, output / "best.pth")
    print(f"验证集 mIoU 最优权重：{(output / 'best.pth').resolve()}")


def main():
    parser = argparse.ArgumentParser(description="使用同一 YOLO 多边形标签训练 Mask R-CNN / U-Net++ 对比基线")
    parser.add_argument("--model", choices=["maskrcnn", "unetpp"], required=True)
    parser.add_argument("--data", required=True)
    parser.add_argument("--epochs", type=int, default=80)
    parser.add_argument("--imgsz", type=int, default=512)
    parser.add_argument("--batch", type=int, default=2)
    parser.add_argument("--workers", type=int, default=0)
    parser.add_argument("--device", default="cuda" if torch.cuda.is_available() else "cpu")
    parser.add_argument("--lr", type=float, default=1e-4)
    parser.add_argument("--base-channels", type=int, default=16)
    parser.add_argument("--pretrained-backbone", action="store_true")
    parser.add_argument("--output", default="runs/baselines")
    args = parser.parse_args()
    if not Path(args.data).is_file():
        parser.error(f"数据集 YAML 不存在：{args.data}")
    if args.model == "unetpp":
        train_unetpp(args)
    else:
        train_maskrcnn(args)


if __name__ == "__main__":
    main()
