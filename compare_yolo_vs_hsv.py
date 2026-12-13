#!/usr/bin/env python3
"""
So sánh trực tiếp giữa:
  1) Mô hình AI: YOLOv8n (yolov8n_v26.pt)
  2) Phương pháp thị giác máy tính cổ điển (không dùng AI):
     Phân đoạn màu HSV + phân loại theo ngưỡng màu sắc (Hue) và hình dạng (tỷ lệ khung)
trên cùng tập kiểm thử 225 ảnh mô phỏng (yolo_v26/images/test).
"""
import os
import json
import time
import glob
import cv2
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from ultralytics import YOLO

DATASET_DIR = "/home/lhq/kkk/fruit_sorting_v26/datasets/yolo_v26"
IMG_DIR = os.path.join(DATASET_DIR, "images", "test")
LBL_DIR = os.path.join(DATASET_DIR, "labels", "test")
MODEL_PATH = "/home/lhq/kkk/fruit_sorting_doan/src/fruit_robot_gazebo_v1/models/yolov8n_v26.pt"
OUT_JSON = "/home/lhq/kkk/fruit_sorting_doan/experiments/hsv_vs_yolo_benchmark.json"
OUT_FIG = "/home/lhq/kkk/fruit_sorting_doan/figures/fig4_so_sanh_yolo_hsv.png"

NAMES = ["orange", "pear", "mango", "apple", "dragon_fruit"]
VN_NAMES = ["Cam", "Lê", "Xoài", "Táo", "Thanh long"]
TABLE_X1, TABLE_Y1, TABLE_X2, TABLE_Y2 = 171, 124, 469, 355


def load_gt_boxes(lbl_path, w=640, h=480):
    boxes = []
    if not os.path.exists(lbl_path):
        return boxes
    with open(lbl_path, "r") as f:
        for line in f:
            parts = line.strip().split()
            if len(parts) < 5:
                continue
            cls_id = int(parts[0])
            cx, cy, bw, bh = map(float, parts[1:5])
            boxes.append((cls_id, [(cx - bw / 2) * w, (cy - bh / 2) * h, (cx + bw / 2) * w, (cy + bh / 2) * h]))
    return boxes


def box_iou(a, b):
    ix1, iy1 = max(a[0], b[0]), max(a[1], b[1])
    ix2, iy2 = min(a[2], b[2]), min(a[3], b[3])
    inter = max(0.0, ix2 - ix1) * max(0.0, iy2 - iy1)
    union = max(0.0, a[2] - a[0]) * max(0.0, a[3] - a[1]) + max(0.0, b[2] - b[0]) * max(0.0, b[3] - b[1]) - inter
    return inter / union if union > 1e-6 else 0.0


def detect_hsv_shape(img_bgr):
    roi = img_bgr[TABLE_Y1:TABLE_Y2, TABLE_X1:TABLE_X2]
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    h_ch, s_ch, v_ch = cv2.split(hsv)

    mask = ((s_ch >= 105) & (v_ch >= 45)).astype(np.uint8) * 255
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    preds = []
    for cnt in contours:
        area = cv2.contourArea(cnt)
        if area < 900 or area > 14000:
            continue
        x, y, bw, bh = cv2.boundingRect(cnt)
        rw, rh = cv2.minAreaRect(cnt)[1]
        if min(rw, rh) < 10:
            continue
        aspect = max(rw, rh) / max(min(rw, rh), 1e-5)

        c_mask = np.zeros(mask.shape, dtype=np.uint8)
        cv2.drawContours(c_mask, [cnt], -1, 255, -1)
        h_vals = h_ch[c_mask == 255]
        if len(h_vals) < 50:
            continue

        h_rad = h_vals.astype(np.float32) * (2.0 * np.pi / 180.0)
        mean_angle = np.arctan2(np.mean(np.sin(h_rad)), np.mean(np.cos(h_rad)))
        if mean_angle < 0:
            mean_angle += 2.0 * np.pi
        h_mean = mean_angle * (180.0 / (2.0 * np.pi))
        green_ratio = float(np.mean((h_vals >= 28) & (h_vals <= 75)))

        if 25.0 <= h_mean <= 72.0:
            cls_id = 1
        elif (135.0 <= h_mean <= 173.0) or (h_mean >= 165.0 and green_ratio > 0.03):
            cls_id = 4
        elif h_mean < 9.5 or h_mean > 173.0:
            cls_id = 3
        else:
            cls_id = 2 if (aspect >= 1.24 or h_mean >= 18.5) else 0

        preds.append((cls_id, [float(x + TABLE_X1), float(y + TABLE_Y1), float(x + bw + TABLE_X1), float(y + bh + TABLE_Y1)]))
    return preds


def evaluate_predictions(all_gt, all_preds, iou_thr=0.50):
    tp = np.zeros(len(NAMES), dtype=int)
    fp = np.zeros(len(NAMES), dtype=int)
    fn = np.zeros(len(NAMES), dtype=int)
    for gts, preds in zip(all_gt, all_preds):
        matched_gt, matched_pred = set(), set()
        pairs = sorted([(box_iou(pb, gb), pi, gi) for pi, (_, pb) in enumerate(preds) for gi, (_, gb) in enumerate(gts) if box_iou(pb, gb) >= iou_thr], reverse=True)
        for _, pi, gi in pairs:
            if pi not in matched_pred and gi not in matched_gt and preds[pi][0] == gts[gi][0]:
                matched_pred.add(pi); matched_gt.add(gi); tp[gts[gi][0]] += 1
        for _, pi, gi in pairs:
            if pi not in matched_pred and gi not in matched_gt:
                matched_pred.add(pi); matched_gt.add(gi); fp[preds[pi][0]] += 1; fn[gts[gi][0]] += 1
        for pi, (pc, _) in enumerate(preds):
            if pi not in matched_pred: fp[pc] += 1
        for gi, (gc, _) in enumerate(gts):
            if gi not in matched_gt: fn[gc] += 1

    per_class = {}
    for i, name in enumerate(NAMES):
        p = tp[i] / (tp[i] + fp[i]) if (tp[i] + fp[i]) > 0 else 0.0
        r = tp[i] / (tp[i] + fn[i]) if (tp[i] + fn[i]) > 0 else 0.0
        f1 = 2 * p * r / (p + r) if (p + r) > 0 else 0.0
        per_class[name] = {"tp": int(tp[i]), "fp": int(fp[i]), "fn": int(fn[i]), "precision": round(p * 100, 2), "recall": round(r * 100, 2), "f1": round(f1 * 100, 2)}

    tot_tp, tot_fp, tot_fn = int(tp.sum()), int(fp.sum()), int(fn.sum())
    mp = tot_tp / (tot_tp + tot_fp) if (tot_tp + tot_fp) > 0 else 0.0
    mr = tot_tp / (tot_tp + tot_fn) if (tot_tp + tot_fn) > 0 else 0.0
    mf1 = 2 * mp * mr / (mp + mr) if (mp + mr) > 0 else 0.0
    return {"total_gt": int(tot_tp + tot_fn), "tp": tot_tp, "fp": tot_fp, "fn": tot_fn, "precision": round(mp * 100, 2), "recall": round(mr * 100, 2), "f1": round(mf1 * 100, 2), "per_class": per_class}


def plot_comparison(res_yolo, res_hsv):
    os.makedirs(os.path.dirname(OUT_FIG), exist_ok=True)
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10.5, "axes.edgecolor": "#444444", "axes.linewidth": 0.9})
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.0, 4.6), gridspec_kw={"width_ratios": [1.55, 1.0]})

    x = np.arange(len(NAMES))
    w = 0.38
    f1_yolo = [res_yolo["per_class"][n]["f1"] for n in NAMES]
    f1_hsv = [res_hsv["per_class"][n]["f1"] for n in NAMES]
    b1 = ax1.bar(x - w / 2 - 0.015, f1_yolo, width=w, label="YOLOv8n (AI - Học sâu)", color="#1f77b4", edgecolor="#124a73", linewidth=0.8)
    b2 = ax1.bar(x + w / 2 + 0.015, f1_hsv, width=w, label="Màu sắc HSV + Hình dạng (Cổ điển)", color="#ff7f0e", edgecolor="#a65208", linewidth=0.8)
    for bar in b1:
        ax1.text(bar.get_x() + bar.get_width() / 2, bar.get_height() + 0.35, f"{bar.get_height():.1f}%", ha="center", va="bottom", fontsize=8.3, fontweight="bold", color="#124a73")
    for bar in b2:
        ax1.text(bar.get_x() + bar.get_width() / 2, bar.get_height() + 0.35, f"{bar.get_height():.1f}%", ha="center", va="bottom", fontsize=8.3, fontweight="bold", color="#994b06")
    ax1.set_xticks(x); ax1.set_xticklabels(VN_NAMES); ax1.set_ylim(88, 103.5)
    ax1.set_ylabel("Chỉ số F1-score (%)"); ax1.set_title("(a) So sánh F1-score theo từng loại quả (IoU ≥ 0,5)")
    ax1.grid(axis="y", linestyle="--", alpha=0.45); ax1.legend(loc="lower right", frameon=True, fontsize=8.6)

    metrics = ["Precision", "Recall", "F1-score"]
    m_x = np.arange(len(metrics))
    v_yolo = [res_yolo["precision"], res_yolo["recall"], res_yolo["f1"]]
    v_hsv = [res_hsv["precision"], res_hsv["recall"], res_hsv["f1"]]
    c1 = ax2.bar(m_x - w / 2 - 0.015, v_yolo, width=w, label="YOLOv8n", color="#1f77b4", edgecolor="#124a73", linewidth=0.8)
    c2 = ax2.bar(m_x + w / 2 + 0.015, v_hsv, width=w, label="HSV + Hình dạng", color="#ff7f0e", edgecolor="#a65208", linewidth=0.8)
    for bar in c1:
        ax2.text(bar.get_x() + bar.get_width() / 2, bar.get_height() + 0.35, f"{bar.get_height():.1f}%", ha="center", va="bottom", fontsize=8.3, fontweight="bold", color="#124a73")
    for bar in c2:
        ax2.text(bar.get_x() + bar.get_width() / 2, bar.get_height() + 0.35, f"{bar.get_height():.1f}%", ha="center", va="bottom", fontsize=8.3, fontweight="bold", color="#994b06")
    ax2.set_xticks(m_x); ax2.set_xticklabels(metrics); ax2.set_ylim(88, 103.5)
    ax2.set_ylabel("Giá trị (%)"); ax2.set_title("(b) Đánh giá tổng hợp trên 225 ảnh kiểm thử")
    ax2.grid(axis="y", linestyle="--", alpha=0.45); ax2.legend(loc="lower right", frameon=True, fontsize=8.6)

    plt.tight_layout()
    plt.savefig(OUT_FIG, dpi=220)
    plt.close(fig)


def main():
    img_paths = sorted(glob.glob(os.path.join(IMG_DIR, "*.jpg")))
    model = YOLO(MODEL_PATH)
    _ = model.predict(cv2.imread(img_paths[0]), imgsz=640, conf=0.25, verbose=False)
    all_gt, preds_yolo, preds_hsv = [], [], []
    t_yolo = t_hsv = 0.0
    for p in img_paths:
        img = cv2.imread(p)
        stem = os.path.splitext(os.path.basename(p))[0]
        all_gt.append(load_gt_boxes(os.path.join(LBL_DIR, stem + ".txt"), img.shape[1], img.shape[0]))
        t0 = time.perf_counter()
        res = model.predict(img, imgsz=640, conf=0.25, verbose=False)[0]
        t_yolo += (time.perf_counter() - t0)
        preds_yolo.append([(int(b.cls.item()), b.xyxy[0].cpu().numpy().tolist()) for b in res.boxes] if res.boxes is not None else [])
        t0 = time.perf_counter()
        preds_hsv.append(detect_hsv_shape(img))
        t_hsv += (time.perf_counter() - t0)

    eval_yolo = evaluate_predictions(all_gt, preds_yolo)
    eval_hsv = evaluate_predictions(all_gt, preds_hsv)
    eval_yolo["avg_ms"] = round((t_yolo / len(img_paths)) * 1000.0, 2)
    eval_hsv["avg_ms"] = round((t_hsv / len(img_paths)) * 1000.0, 2)

    with open(OUT_JSON, "w", encoding="utf-8") as f:
        json.dump({"num_test_images": len(img_paths), "yolo_v8n": eval_yolo, "hsv_shape_opencv": eval_hsv}, f, indent=2, ensure_ascii=False)
    plot_comparison(eval_yolo, eval_hsv)
    print(f"YOLO: F1={eval_yolo['f1']}% ({eval_yolo['avg_ms']} ms) | HSV+Shape: F1={eval_hsv['f1']}% ({eval_hsv['avg_ms']} ms)")


if __name__ == "__main__":
    main()
