#!/usr/bin/env python3
"""傳統 CV 綠色地毯與紅／藍桶子辨識腳本（支援模擬即時 ROS 2 調參、Foxglove 除錯與離線單圖測試）。

用法 1：模擬即時調參（需先啟動 simulator、fc_adapter、sim_cameras）：
  docker compose --profile tools run --rm gui_tools python3 /orca/tools/cv/drum_cv.py

用法 2：無 GUI + Foxglove 即時調參與遮罩除錯：
  docker compose --profile tools run --rm gui_tools python3 /orca/tools/cv/drum_cv.py --headless

用法 3：不覆寫 /detections，跟 RF-DETR 並排比較：
  docker compose --profile tools run --rm gui_tools python3 /orca/tools/cv/drum_cv.py \\
    --det-topic /cv/detections --img-prefix /cv/detections

用法 4：只找綠墊，發到 /detections/mat，跟 RF-DETR 同時開（drop_ball 找 drum 時用綠墊帶路；模擬的 mat_detector 服務）。
底部畫面另外發 blue_blob（藍桶的位置，detect_blue_blob）和 blue_fill（圓圈裡藍色佔多少，確認在桶子正上方）；
drop_ball_color 在底部找桶、對準只靠這兩個，不用模型：
  docker compose --profile tools run --rm gui_tools python3 /orca/tools/cv/drum_cv.py --headless --mat-only

用法 5：離線單圖測試：
  python3 tools/cv/drum_cv.py --image path/to/img.jpg --mode front --out out.jpg --no-gui
"""

from __future__ import annotations

import argparse
import copy
import dataclasses
import os
import sys
import threading
import time
from typing import Dict, List, Optional, Tuple


@dataclasses.dataclass
class DrumCVParams:
    """傳統 CV 分割與分類參數。"""

    # 綠色地毯分割（CIE Lab 128 為中性：a<128 偏綠、b>128 偏黃；泳池青藍牆固定在 H≈97~98）
    mat_gb_min: int = 0
    mat_a_max: int = 114
    mat_b_min: int = 116
    mat_h_min: int = 35
    mat_h_max: int = 92
    mat_s_min: int = 45
    mat_v_min: int = 35
    mat_min_area_frac: float = 0.008

    # 藍桶門檻（寶藍桶 H≥101、Lab.a≥120、高 B-G、低 Lab.b、高 V 排除深藍泳道線）
    blue_h_min: int = 101
    blue_h_max: int = 135
    blue_a_min: int = 120
    blue_da_min: int = 8
    blue_dbg_min: int = 15
    blue_db_max: int = -6
    blue_bg_min: int = 25
    blue_b_max: int = 112
    blue_s_min: int = 60
    blue_v_min: int = 90

    # 紅／暗桶門檻（近距偏紅高 Lab.a、遠距紅光衰減呈低 V 深色且 H < blue_h_min）
    red_a_min: int = 132
    dark_v_max: int = 95
    dark_a_min: int = 118

    # 幾何過濾
    min_area_frac: float = 0.002
    bottom_min_area_frac: float = 0.004
    max_area_frac: float = 0.45
    front_ar_min: float = 0.55
    front_ar_max: float = 2.50
    bottom_ar_min: float = 0.60
    bottom_ar_max: float = 1.65
    front_solidity_min: float = 0.50
    bottom_solidity_min: float = 0.70
    # 底部模式碰到影像邊緣的桶子被切掉一塊，放寬
    bottom_border_ar_min: float = 0.35
    bottom_border_ar_max: float = 2.60
    bottom_border_solidity_min: float = 0.55

    # 底部的藍色塊（detect_blue_blob）；寬高比、實心度用上面 bottom_ar_*、bottom_solidity_min
    # 面積比跟鏡頭視角、離桶口多遠有關，換鏡頭或投球深度要重算
    blob_min_area_frac: float = 0.005   # 640×480 時約 1500 px，直徑約 44 px
    blob_border_ar_min: float = 0.2     # 被畫面邊緣切到時的寬高比：窄鏡頭常常只看到桶子的一條
    blob_border_ar_max: float = 5.0
    blob_ellipse_min: float = 0.85
    blob_ellipse_max: float = 1.12
    blob_mat_min: float = 0.35          # 上下左右每一側的外圍至少這麼多是綠墊，那一側才算有綠墊


@dataclasses.dataclass
class DrumDetection:
    """單一偵測到的桶子與其特徵數值。"""

    label: str
    score: float
    bbox: Tuple[int, int, int, int]  # x1, y1, x2, y2
    area: float
    solidity: float
    aspect: float
    med_bg: float
    med_a: float
    med_b: float
    med_v: float
    med_h: float


@dataclasses.dataclass
class CVResult:
    """單幀完整辨識結果（供發布與 debug 疊圖使用）。"""

    mode: str
    mat_contours: list
    mat_hull: Optional[object]
    mat_bbox: Optional[Tuple[int, int, int, int]]
    mat_score: float
    mat_mask: object
    mat_hull_mask: object
    roi_mask: Optional[object]
    blue_mask: object
    red_mask: object
    detections: List[DrumDetection]


def _ellipse_kernel(size: int):
    import cv2

    return cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (size, size))


def segment_green_mat(bgr, lab, hsv, gb, params: DrumCVParams):
    """從 BGR/Lab/HSV 與 G-B 特徵圖分割綠色地毯。

    回傳 (contours, hull, mat_bbox, mat_score, mat_mask, hull_mask)。
    """
    import cv2
    import numpy as np

    h, w = bgr.shape[:2]
    img_area = float(h * w)
    a_ch = lab[:, :, 1]
    b_ch = lab[:, :, 2]
    h_ch = hsv[:, :, 0]
    s_ch = hsv[:, :, 1]
    v_ch = hsv[:, :, 2]

    raw = (
        (gb >= params.mat_gb_min)
        & (a_ch <= params.mat_a_max)
        & (b_ch >= params.mat_b_min)
        & (h_ch >= params.mat_h_min)
        & (h_ch <= params.mat_h_max)
        & (s_ch >= params.mat_s_min)
        & (v_ch >= params.mat_v_min)
    ).astype(np.uint8) * 255

    opened = cv2.morphologyEx(raw, cv2.MORPH_OPEN, _ellipse_kernel(5))
    closed = cv2.morphologyEx(opened, cv2.MORPH_CLOSE, _ellipse_kernel(11))

    contours, _ = cv2.findContours(closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    min_mat_area = params.mat_min_area_frac * img_area
    valid = [c for c in contours if cv2.contourArea(c) >= min_mat_area]

    mat_mask = np.zeros((h, w), dtype=np.uint8)
    hull_mask = np.zeros((h, w), dtype=np.uint8)
    if not valid:
        return [], None, None, 0.0, mat_mask, hull_mask

    valid.sort(key=cv2.contourArea, reverse=True)
    largest_area = cv2.contourArea(valid[0])
    # 保留主體與面積至少為主體 20% 的相鄰塊，同時保留地毯內部的桶子洞（bitwise_and closed）
    kept = [c for c in valid if cv2.contourArea(c) >= 0.2 * largest_area]
    outer_mask = np.zeros((h, w), dtype=np.uint8)
    cv2.drawContours(outer_mask, kept, -1, 255, cv2.FILLED)
    mat_mask = cv2.bitwise_and(closed, outer_mask)

    all_pts = np.vstack(kept)
    hull = cv2.convexHull(all_pts)
    cv2.drawContours(hull_mask, [hull], -1, 255, cv2.FILLED)
    x, y, bw, bh = cv2.boundingRect(hull)
    mat_bbox = (x, y, x + bw, y + bh)

    total_area = sum(cv2.contourArea(c) for c in kept)
    area_frac = total_area / img_area
    mat_score = float(np.clip(0.60 + 0.35 * min(1.0, (area_frac - params.mat_min_area_frac) / 0.25), 0.60, 0.95))
    return kept, hull, mat_bbox, mat_score, mat_mask, hull_mask


def _build_front_roi(mat_mask):
    """依地毯每欄上緣往上延伸建立搜尋帶，排除池壁高處與水面反光。"""
    import cv2
    import numpy as np

    h, w = mat_mask.shape[:2]
    ys, xs = np.where(mat_mask > 0)
    roi = np.zeros((h, w), dtype=np.uint8)
    if len(xs) == 0:
        return roi

    x_min, x_max = int(xs.min()), int(xs.max())
    y_min, y_max = int(ys.min()), int(ys.max())
    mw = max(1, x_max - x_min + 1)
    mh = max(1, y_max - y_min + 1)
    band_h = max(int(0.9 * mh), int(0.18 * h))

    col_has = np.any(mat_mask > 0, axis=0)
    top_y = np.where(col_has, np.argmax(mat_mask > 0, axis=0), h)
    bot_y = np.where(col_has, h - 1 - np.argmax((mat_mask > 0)[::-1, :], axis=0), 0)

    for x in range(x_min, x_max + 1):
        if not col_has[x]:
            continue
        y0 = max(0, int(top_y[x]) - band_h)
        y1 = min(h, int(bot_y[x]) + 1)
        roi[y0:y1, x] = 255

    pad_x = max(5, int(0.05 * mw))
    roi = cv2.dilate(roi, cv2.getStructuringElement(cv2.MORPH_RECT, (2 * pad_x + 1, 1)))
    return roi


def _estimate_wall_background(roi_mask, mat_mask, bg, lab, hsv) -> Tuple[float, float, float]:
    """從搜尋帶上半部（非地毯且較亮的泳池牆區域）估計同幀背景水色中位數 (wall_bg, wall_a, wall_b)。"""
    import numpy as np

    rys = np.where(roi_mask > 0)[0]
    if len(rys) > 0:
        y_mid = (int(rys.min()) + int(rys.max())) // 2
        upper_mask = np.zeros_like(roi_mask, dtype=bool)
        upper_mask[: y_mid + 1, :] = True
        wall_px = upper_mask & (roi_mask > 0) & (mat_mask == 0) & (hsv[:, :, 2] >= 80)
        if np.count_nonzero(wall_px) >= 100:
            return (
                float(np.median(bg[wall_px])),
                float(np.median(lab[:, :, 1][wall_px])),
                float(np.median(lab[:, :, 2][wall_px])),
            )

    # 備援：取地毯以上所有非地毯偏亮像素
    mys = np.where(mat_mask > 0)[0]
    if len(mys) > 0:
        y_top = int(mys.min())
        above_px = np.zeros_like(roi_mask, dtype=bool)
        above_px[:y_top, :] = True
        wall_px = above_px & (mat_mask == 0) & (hsv[:, :, 2] >= 80)
        if np.count_nonzero(wall_px) >= 100:
            return (
                float(np.median(bg[wall_px])),
                float(np.median(lab[:, :, 1][wall_px])),
                float(np.median(lab[:, :, 2][wall_px])),
            )

    return (30.0, 112.0, 100.0)


def _classify_and_score(
    cnt_mask, lab, hsv, bg, area: float, solidity: float, aspect: float, bbox, params: DrumCVParams
) -> Optional[DrumDetection]:
    """對候選輪廓內縮取中位數顏色特徵，區分 blue_drum / red_drum 並計算分數。"""
    import cv2
    import numpy as np

    eroded = cv2.erode(cnt_mask, _ellipse_kernel(5))
    sample = eroded if np.count_nonzero(eroded) >= 12 else cnt_mask
    if np.count_nonzero(sample) == 0:
        return None

    mask_bool = sample > 0
    med_bg = float(np.median(bg[mask_bool]))
    med_a = float(np.median(lab[:, :, 1][mask_bool]))
    med_b = float(np.median(lab[:, :, 2][mask_bool]))
    med_h = float(np.median(hsv[:, :, 0][mask_bool]))
    med_v = float(np.median(hsv[:, :, 2][mask_bool]))

    is_blue = (
        params.blue_h_min <= med_h <= params.blue_h_max
        and med_a >= params.blue_a_min
        and med_bg >= params.blue_bg_min
        and med_b <= params.blue_b_max
        and med_v >= params.blue_v_min
    )
    is_red_bright = med_a >= params.red_a_min and not is_blue
    is_red_dark = med_v <= params.dark_v_max and med_a >= params.dark_a_min and med_h < params.blue_h_min

    if is_blue:
        label = 'blue_drum'
        margin_h = min(1.0, max(0.0, (med_h - params.blue_h_min) / 6.0))
        margin_a = min(1.0, max(0.0, (med_a - params.blue_a_min) / 18.0))
        margin_bg = min(1.0, max(0.0, (med_bg - params.blue_bg_min) / 35.0))
        color_conf = 0.55 + 0.45 * (0.4 * margin_h + 0.3 * margin_a + 0.3 * margin_bg)
    elif is_red_bright or is_red_dark:
        label = 'red_drum'
        if is_red_bright:
            margin_a = min(1.0, max(0.0, (med_a - params.red_a_min) / 25.0))
            color_conf = 0.55 + 0.45 * margin_a
        else:
            margin_v = min(1.0, max(0.0, (params.dark_v_max - med_v) / 45.0))
            color_conf = 0.50 + 0.40 * margin_v
    else:
        return None

    score = float(np.clip(color_conf * (0.55 + 0.45 * min(1.0, solidity)), 0.35, 0.98))
    return DrumDetection(
        label=label,
        score=score,
        bbox=bbox,
        area=area,
        solidity=solidity,
        aspect=aspect,
        med_bg=med_bg,
        med_a=med_a,
        med_b=med_b,
        med_v=med_v,
        med_h=med_h,
    )


def bottom_blue_mask(lab, hsv, bg, p: DrumCVParams):
    """底部畫面裡「藍桶的顏色」→ bool 遮罩。detect_drums(bottom)、blue_fill、detect_blue_blob 共用，門檻只有一份。

    輸入都來自模糊過的影像；bg = B − G（int16，不能用 uint8 相減，會繞回 255）。
    """
    return (
        (hsv[:, :, 0] >= p.blue_h_min)
        & (hsv[:, :, 0] <= p.blue_h_max)
        & (lab[:, :, 1] >= p.blue_a_min)
        & (bg >= p.blue_bg_min)
        & (lab[:, :, 2] <= p.blue_b_max)
        & (hsv[:, :, 1] >= p.blue_s_min)
        & (hsv[:, :, 2] >= p.blue_v_min)
    )


@dataclasses.dataclass
class BlueBlob:
    """底部畫面裡一塊通過全部檢查的藍色（detect_blue_blob）。"""

    bbox: Tuple[int, int, int, int]     # x1, y1, x2, y2：凸包的外接框，中心就是桶口的中心
    area_frac: float                    # 凸包面積 / 畫面面積
    solidity: float                     # 輪廓面積 / 凸包面積
    aspect: float                       # 寬 / 高
    ellipse_fill: float                 # 凸包面積 / 同樣寬高的橢圓面積：圓、橢圓 ≈ 1，長方形 ≈ 1.27
    mat_frac: float                     # 看得到的那幾側平均有多少是綠墊
    surrounded: bool                    # 左右兩側（或上下兩側）都是綠墊：確定是綠墊上的東西，不是綠墊旁邊的池底
    clipped: bool                       # 碰到畫面邊緣：只看到一部分，中心偏向畫面內側，方向還是對的

    @property
    def score(self):
        """0.5～1，被畫面切到的減 0.1。全部檢查都過了才有 BlueBlob，所以一定高於任務端的門檻（bottom_min_score 0.35）。"""
        return 0.5 + 0.5 * self.solidity * min(1.0, self.mat_frac) - 0.1 * self.clipped


def _mat_sides(mat_mask, hull, bbox):
    """藍色塊外圍（離它 0.08～0.35 個直徑）的上、下、左、右各有多少是綠墊 → {'L': 比例, …}；
    那一側碰到畫面邊緣、看不到外圍就是 None。

    分四側看，不能看整圈的平均：綠墊旁邊的池底被當成藍色時，看得到的外圍也幾乎全是綠的，但只有一側。
    """
    import cv2
    import numpy as np

    h, w = mat_mask.shape[:2]
    x, y, bw, bh = bbox
    d = max(bw, bh)
    pad = int(0.35 * d) + 2
    x0, y0, x1, y1 = max(0, x - pad), max(0, y - pad), min(w, x + bw + pad), min(h, y + bh + pad)
    outside = np.full((y1 - y0, x1 - x0), 255, np.uint8)
    cv2.drawContours(outside, [hull], -1, 0, -1, offset=(-x0, -y0))
    dist = cv2.distanceTransform(outside, cv2.DIST_L2, 3)
    ring = (dist > 0.08 * d) & (dist < 0.35 * d)
    yy, xx = np.ogrid[y0:y1, x0:x1]
    nx, ny = (xx - x - bw / 2.0) / bw, (yy - y - bh / 2.0) / bh
    green = mat_mask[y0:y1, x0:x1] > 0
    flat, cut = np.abs(nx) >= np.abs(ny), {'L': x <= 2, 'R': x + bw >= w - 2, 'T': y <= 2, 'B': y + bh >= h - 2}
    out = {}
    for side, sector in (('L', flat & (nx < 0)), ('R', flat & (nx > 0)), ('T', ~flat & (ny < 0)), ('B', ~flat & (ny > 0))):
        m = ring & sector
        out[side] = None if cut[side] or np.count_nonzero(m) < 0.0005 * h * w else float(green[m].mean())
    return out


def detect_blue_blob(bgr, params: Optional[DrumCVParams] = None, reject: Optional[list] = None) -> Optional[BlueBlob]:
    """底部畫面裡最大的一塊「像藍桶的藍色」；沒有就 None。reject 給一個 list 時，被刷掉的原因會加進去（調參用）。

    顏色 → 開閉運算 → 外輪廓 → 凸包 → 面積、寬高比、實心度、橢圓度、外圍綠墊。全部通過才算。
    外圍綠墊分四側看：完整的至少三側是綠墊；被切到的，看得到的每一側都要是綠墊，而且至少兩側。
    沒有面積上限：整片池底、綠墊旁邊的池底都過不了這關。
    碰到畫面邊緣的（clipped）放寬形狀、不看橢圓度：給左右掃、往它那邊移用。能不能放球還是看圓圈裡的藍色（blue_fill）。
    同時有完整的和被切到的，用完整的。
    """
    import cv2
    import numpy as np

    p = params or DrumCVParams()
    h, w = bgr.shape[:2]
    blurred = cv2.GaussianBlur(bgr, (5, 5), 0)
    lab = cv2.cvtColor(blurred, cv2.COLOR_BGR2LAB)
    hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
    b16, g16 = blurred[:, :, 0].astype(np.int16), blurred[:, :, 1].astype(np.int16)

    mask = bottom_blue_mask(lab, hsv, b16 - g16, p).astype(np.uint8) * 255
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, _ellipse_kernel(5))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, _ellipse_kernel(9))
    # 只要外輪廓：桶內的陰影、白球在中間挖的洞不影響
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None

    mat_mask = partial = None
    for c in sorted(contours, key=cv2.contourArea, reverse=True):
        area = float(cv2.contourArea(c))
        hull = cv2.convexHull(c)
        hull_area = float(cv2.contourArea(hull))
        frac = hull_area / (h * w)
        if frac < p.blob_min_area_frac:
            if reject is not None:
                reject.append(f'面積 {frac:.4f} 太小')
            if area < 0.25 * p.blob_min_area_frac * h * w:
                break                   # 照面積排的，後面只會更小
            continue
        x, y, bw, bh = cv2.boundingRect(hull)
        aspect, solidity = bw / float(bh), area / hull_area
        clipped = x <= 2 or y <= 2 or x + bw >= w - 2 or y + bh >= h - 2
        ar_min, ar_max = ((p.blob_border_ar_min, p.blob_border_ar_max) if clipped
                          else (p.bottom_ar_min, p.bottom_ar_max))
        sol_min = p.bottom_border_solidity_min if clipped else p.bottom_solidity_min
        ellipse_fill = hull_area / (np.pi / 4.0 * bw * bh)
        why = ''
        if not ar_min <= aspect <= ar_max:
            why = f'寬高比 {aspect:.2f}'
        elif solidity < sol_min:
            why = f'實心度 {solidity:.2f}'
        elif not clipped and not p.blob_ellipse_min <= ellipse_fill <= p.blob_ellipse_max:
            why = f'橢圓度 {ellipse_fill:.2f}'
        mat_frac, green = 0.0, set()
        if not why:
            if mat_mask is None:
                mat_mask = segment_green_mat(blurred, lab, hsv, g16 - b16, p)[4]
            sides = _mat_sides(mat_mask, hull, (x, y, bw, bh))
            seen = [v for v in sides.values() if v is not None]
            green = {k for k, v in sides.items() if v is not None and v >= p.blob_mat_min}
            mat_frac = sum(seen) / len(seen) if seen else 0.0
            if len(green) < (len(seen) if clipped else 3) or len(green) < 2:
                why = '外圍綠墊 ' + ' '.join(f'{k}={"看不到" if v is None else format(v, ".2f")}' for k, v in sides.items())
        if why:
            if reject is not None:
                reject.append(why)
            continue
        blob = BlueBlob((x, y, x + bw, y + bh), frac, solidity, aspect, ellipse_fill, mat_frac,
                        {'L', 'R'} <= green or {'T', 'B'} <= green, clipped)
        if not clipped:
            return blob
        partial = partial or blob       # 先留著，看後面有沒有完整的
    return partial


def detect_drums(bgr, mode: str = 'front', params: Optional[DrumCVParams] = None, mat_only: bool = False) -> CVResult:
    """對單張 BGR 影像做綠色地毯分割與紅／藍桶偵測。mode 為 'front' 或 'bottom'。mat_only：只找地毯，不找桶子。"""
    import cv2
    import numpy as np

    if params is None:
        params = DrumCVParams()

    h, w = bgr.shape[:2]
    img_area = float(h * w)
    blurred = cv2.GaussianBlur(bgr, (5, 5), 0)
    lab = cv2.cvtColor(blurred, cv2.COLOR_BGR2LAB)
    hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)

    b_i16 = blurred[:, :, 0].astype(np.int16)
    g_i16 = blurred[:, :, 1].astype(np.int16)
    gb = g_i16 - b_i16
    bg = b_i16 - g_i16

    mat_contours, mat_hull, mat_bbox, mat_score, mat_mask, mat_hull_mask = segment_green_mat(
        blurred, lab, hsv, gb, params
    )
    empty_mask = np.zeros((h, w), dtype=np.uint8)
    if mat_only or not mat_contours:
        return CVResult(
            mode=mode,
            mat_contours=mat_contours,
            mat_hull=mat_hull,
            mat_bbox=mat_bbox,
            mat_score=mat_score,
            mat_mask=mat_mask,
            mat_hull_mask=mat_hull_mask,
            roi_mask=empty_mask,
            blue_mask=empty_mask,
            red_mask=empty_mask,
            detections=[],
        )

    a_ch = lab[:, :, 1]
    b_ch = lab[:, :, 2]
    h_ch = hsv[:, :, 0]
    s_ch = hsv[:, :, 1]
    v_ch = hsv[:, :, 2]

    detections: List[DrumDetection] = []

    if mode == 'front':
        roi_mask = _build_front_roi(mat_mask)
        wall_bg, wall_a, wall_b = _estimate_wall_background(roi_mask, mat_mask, bg, lab, hsv)

        blue_color = (
            (h_ch >= params.blue_h_min)
            & (h_ch <= params.blue_h_max)
            & (a_ch >= max(float(params.blue_a_min), wall_a + params.blue_da_min))
            & (bg >= max(float(params.blue_bg_min), wall_bg + params.blue_dbg_min))
            & (b_ch <= min(float(params.blue_b_max), wall_b + params.blue_db_max))
            & (s_ch >= params.blue_s_min)
            & (v_ch >= params.blue_v_min)
        )
        red_color = (
            (a_ch >= params.red_a_min)
            | ((v_ch <= params.dark_v_max) & (a_ch >= params.dark_a_min) & (h_ch < params.blue_h_min))
        ) & (~blue_color)

        search = (roi_mask > 0) & (mat_mask == 0)

        blue_mask = cv2.morphologyEx((blue_color & search).astype(np.uint8) * 255, cv2.MORPH_OPEN, _ellipse_kernel(5))
        blue_mask = cv2.morphologyEx(blue_mask, cv2.MORPH_CLOSE, _ellipse_kernel(9))

        red_mask = cv2.morphologyEx((red_color & search).astype(np.uint8) * 255, cv2.MORPH_OPEN, _ellipse_kernel(5))
        red_mask = cv2.morphologyEx(red_mask, cv2.MORPH_CLOSE, _ellipse_kernel(9))

        contact_k = max(9, int(0.03 * h) | 1)
        mat_contact = cv2.dilate(mat_mask, _ellipse_kernel(contact_k))
        mat_ys = np.where(mat_mask > 0)[0]
        mat_bottom_y = int(mat_ys.max()) if len(mat_ys) else h

        min_area = params.min_area_frac * img_area
        max_area = params.max_area_frac * img_area

        for cand_mask in (blue_mask, red_mask):
            cnts, _ = cv2.findContours(cand_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for c in cnts:
                area = float(cv2.contourArea(c))
                if area < min_area or area > max_area:
                    continue
                x, y, bw, bh = cv2.boundingRect(c)
                if bw <= 0 or bh <= 0:
                    continue
                aspect = bw / float(bh)
                if not (params.front_ar_min <= aspect <= params.front_ar_max):
                    continue
                hull = cv2.convexHull(c)
                hull_area = float(cv2.contourArea(hull))
                solidity = area / hull_area if hull_area > 0 else 0.0
                if solidity < params.front_solidity_min:
                    continue

                y_foot = min(y + bh, max(y + 1, y + int(0.75 * bh)))
                if np.count_nonzero(mat_contact[y_foot : y + bh, x : x + bw]) == 0:
                    continue

                cnt_mask = np.zeros((h, w), dtype=np.uint8)
                cv2.drawContours(cnt_mask, [c], -1, 255, cv2.FILLED)
                det = _classify_and_score(
                    cnt_mask, lab, hsv, bg, area, solidity, aspect, (x, y, x + bw, y + bh), params
                )
                if det is None:
                    continue
                if det.label == 'red_drum' and (y + bh) >= mat_bottom_y - 12 and det.med_a < params.red_a_min:
                    if aspect > 2.1 or (aspect > 1.5 and solidity < 0.75):
                        continue
                detections.append(det)
    else:
        blue_color = bottom_blue_mask(lab, hsv, bg, params)
        red_color = (
            (a_ch >= params.red_a_min)
            | ((v_ch <= params.dark_v_max) & (a_ch >= params.dark_a_min) & (h_ch < params.blue_h_min))
        ) & (~blue_color)

        # 底部模式只在綠墊凸包內部挖洞（避免誤抓地毯外的深藍泳道線）
        holes = (mat_hull_mask > 0) & (mat_mask == 0)
        cand = holes.astype(np.uint8) * 255
        cand = cv2.morphologyEx(cand, cv2.MORPH_OPEN, _ellipse_kernel(5))
        cand = cv2.morphologyEx(cand, cv2.MORPH_CLOSE, _ellipse_kernel(7))

        roi_mask = mat_hull_mask.copy()
        blue_mask = ((cand > 0) & blue_color).astype(np.uint8) * 255
        red_mask = ((cand > 0) & red_color).astype(np.uint8) * 255

        min_area = params.bottom_min_area_frac * img_area
        max_area = params.max_area_frac * img_area

        cnts, _ = cv2.findContours(cand, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in cnts:
            area = float(cv2.contourArea(c))
            if area < min_area or area > max_area:
                continue
            x, y, bw, bh = cv2.boundingRect(c)
            if bw <= 0 or bh <= 0:
                continue
            aspect = bw / float(bh)
            hull = cv2.convexHull(c)
            hull_area = float(cv2.contourArea(hull))
            solidity = area / hull_area if hull_area > 0 else 0.0
            at_border = x <= 2 or y <= 2 or x + bw >= w - 2 or y + bh >= h - 2
            if at_border:
                ar_min, ar_max = params.bottom_border_ar_min, params.bottom_border_ar_max
                sol_min = params.bottom_border_solidity_min
            else:
                ar_min, ar_max = params.bottom_ar_min, params.bottom_ar_max
                sol_min = params.bottom_solidity_min
            if not (ar_min <= aspect <= ar_max) or solidity < sol_min:
                continue

            cnt_mask = np.zeros((h, w), dtype=np.uint8)
            cv2.drawContours(cnt_mask, [c], -1, 255, cv2.FILLED)
            det = _classify_and_score(
                cnt_mask, lab, hsv, bg, area, solidity, aspect, (x, y, x + bw, y + bh), params
            )
            if det is not None:
                detections.append(det)

    detections.sort(key=lambda d: d.score, reverse=True)
    return CVResult(
        mode=mode,
        mat_contours=mat_contours,
        mat_hull=mat_hull,
        mat_bbox=mat_bbox,
        mat_score=mat_score,
        mat_mask=mat_mask,
        mat_hull_mask=mat_hull_mask,
        roi_mask=roi_mask,
        blue_mask=blue_mask,
        red_mask=red_mask,
        detections=detections,
    )


FILL_SIZES = (0.06, 0.09, 0.13, 0.19, 0.28, 0.375, 0.5)     # 圓圈的直徑 / 畫面寬


FILL_OF_BLOB = 0.74         # 看得到藍色塊時多一個圓圈，直徑是藍色塊的幾倍（CenterOver 的 fill_size 0.75 以下）


def blue_fill(bgr, params: Optional[DrumCVParams] = None, aim: Tuple[float, float] = (0.0, 0.0),
              blob: Optional[BlueBlob] = None) -> List[Tuple[float, Tuple[int, int, int, int]]]:
    """以 aim 為圓心的圓圈裡，藍桶的顏色佔多少（0～1）→ [(比例, 圓圈的外框)]，小的在前。

    aim：電磁鐵正下方在畫面的位置（畫面中央 0、右緣／下緣 +1），同 drop_ball_color 的 aim_x、aim_y。
    每個 FILL_SIZES 一個圓圈；給了 blob 再多一個，直徑是它的 FILL_OF_BLOB 倍（任務端就用這個，門檻才不會隨高度跳動）。
    blob 的左右（或上下）沒有都是綠墊（surrounded）：比例一律給 0，不准放球；它的位置還是可以拿來決定往哪移。

    船在藍桶正上方時圓圈整個是藍的，偏掉就會露出綠墊、池底。要用哪個圓圈由任務端照桶子在畫面裡的大小挑
    （比桶子小一點的，orca_mission 的 CenterOver），所以跟鏡頭視角、深度無關。
    不看整個畫面的比例：桶子只要還完整在畫面裡，偏了比例也不會變（2026-12-30 模擬、70° 鏡頭：
    正中央 0.24，偏 0.3 個直徑還是 0.24）。顏色門檻同底部的藍桶，但不要求看得到綠墊。
    """
    import cv2
    import numpy as np

    p = params or DrumCVParams()
    h, w = bgr.shape[:2]
    blurred = cv2.GaussianBlur(bgr, (5, 5), 0)
    lab = cv2.cvtColor(blurred, cv2.COLOR_BGR2LAB)
    hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
    bg = blurred[:, :, 0].astype(np.int16) - blurred[:, :, 1].astype(np.int16)
    blue = bottom_blue_mask(lab, hsv, bg, p)
    cx, cy = w / 2.0 * (1.0 + aim[0]), h / 2.0 * (1.0 + aim[1])
    yy, xx = np.ogrid[:h, :w]
    dist2 = (xx - cx) ** 2 + (yy - cy) ** 2
    radii = [size * w / 2.0 for size in FILL_SIZES]
    if blob is not None:
        x1, y1, x2, y2 = blob.bbox
        radii.append(FILL_OF_BLOB * min(x2 - x1, y2 - y1) / 2.0)
    out = []
    ok = blob is None or blob.surrounded
    for r in sorted(radii):
        box = (int(cx - r), int(cy - r), int(cx + r), int(cy + r))
        out.append((float(blue[dist2 <= r * r].mean()) if ok else 0.0, box))
    return out


def draw_fill(vis, fills):
    """底部除錯畫面：每個圓圈和裡面的藍色比例（≥ 80% 畫綠色）。"""
    import cv2

    for i, (frac, (x1, y1, x2, y2)) in enumerate(fills):
        color = (0, 255, 0) if frac >= 0.8 else (0, 165, 255)
        cv2.circle(vis, ((x1 + x2) // 2, (y1 + y2) // 2), (x2 - x1) // 2, color, 1, cv2.LINE_AA)
        cv2.putText(vis, f'd={x2 - x1}px blue {frac * 100:.0f}%', (8, vis.shape[0] - 10 - 16 * i),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1, cv2.LINE_AA)


def draw_blob(vis, blob):
    """底部除錯畫面：藍色塊的外框、中心和各項數值。"""
    import cv2

    if blob is None:
        return
    x1, y1, x2, y2 = blob.bbox
    cv2.rectangle(vis, (x1, y1), (x2, y2), (255, 255, 0), 2)
    cv2.drawMarker(vis, ((x1 + x2) // 2, (y1 + y2) // 2), (255, 255, 0), cv2.MARKER_CROSS, 14, 2)
    cv2.putText(vis, f'blob {blob.score:.2f} area {blob.area_frac:.3f} sol {blob.solidity:.2f} '
                     f'ell {blob.ellipse_fill:.2f} mat {blob.mat_frac:.2f}', (8, 44),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 0), 1, cv2.LINE_AA)


def build_mask_vis(bgr, res: CVResult):
    """建立彩色遮罩除錯圖（綠=地毯、藍=藍桶候選、紅=紅桶候選、黃線=ROI/凸包）。"""
    import cv2
    import numpy as np

    mask_vis = np.zeros_like(bgr)
    mask_vis[res.mat_mask > 0] = (0, 140, 0)
    mask_vis[res.blue_mask > 0] = (255, 80, 0)
    mask_vis[res.red_mask > 0] = (0, 40, 255)
    if res.roi_mask is not None and np.any(res.roi_mask > 0):
        roi_cnts, _ = cv2.findContours(res.roi_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(mask_vis, roi_cnts, -1, (0, 220, 220), 1)
    cv2.putText(
        mask_vis,
        'MASKS: green=mat, blue=blue_cand, red=red_cand',
        (8, 22),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.48,
        (220, 220, 220),
        1,
        cv2.LINE_AA,
    )
    return mask_vis


def draw_debug(bgr, res: CVResult, show_masks: bool = True):
    """繪製除錯畫面：地毯輪廓／凸包／target_mat 框／ROI、偵測框與色彩數值；可選擇並排遮罩圖。"""
    import cv2
    import numpy as np

    vis = bgr.copy()
    if res.mat_contours:
        cv2.drawContours(vis, res.mat_contours, -1, (0, 220, 0), 2)
    if res.mat_hull is not None:
        cv2.polylines(vis, [res.mat_hull], True, (0, 255, 255), 1, cv2.LINE_AA)
    if res.mat_bbox is not None:
        mx1, my1, mx2, my2 = res.mat_bbox
        cv2.rectangle(vis, (mx1, my1), (mx2, my2), (0, 200, 100), 1)
        cv2.putText(
            vis,
            f'target_mat {res.mat_score:.2f}',
            (mx1 + 4, max(16, my1 + 16)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.48,
            (0, 230, 120),
            1,
            cv2.LINE_AA,
        )
    if res.mode == 'front' and res.roi_mask is not None and np.any(res.roi_mask > 0):
        roi_cnts, _ = cv2.findContours(res.roi_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(vis, roi_cnts, -1, (255, 200, 0), 1)

    for det in res.detections:
        x1, y1, x2, y2 = det.bbox
        color = (255, 100, 0) if det.label == 'blue_drum' else (0, 60, 255)
        cv2.rectangle(vis, (x1, y1), (x2, y2), color, 2)
        tag = f'{det.label} {det.score:.2f}'
        stats = f'H={det.med_h:.0f} BG={det.med_bg:.0f} a={det.med_a:.0f} b={det.med_b:.0f} V={det.med_v:.0f}'
        ty = max(14, y1 - 18)
        cv2.putText(vis, tag, (x1, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2, cv2.LINE_AA)
        cv2.putText(vis, stats, (x1, ty + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (255, 255, 255), 1, cv2.LINE_AA)

    header = f'{res.mode.upper()} | mat={"OK" if res.mat_contours else "NO"} | drums={len(res.detections)}'
    cv2.putText(vis, header, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2, cv2.LINE_AA)

    if not show_masks:
        return vis
    return np.hstack([vis, build_mask_vis(bgr, res)])


def _bbox_iou(a: Tuple[float, float, float, float], b: Tuple[float, float, float, float]) -> float:
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    if inter <= 0.0:
        return 0.0
    area_a = max(0.0, a[2] - a[0]) * max(0.0, a[3] - a[1])
    area_b = max(0.0, b[2] - b[0]) * max(0.0, b[3] - b[1])
    union = area_a + area_b - inter
    return inter / union if union > 0.0 else 0.0


class TemporalTracker:
    """多幀平滑與防閃爍濾波器：EMA 平滑框座標／分數，並濾除單幀反光雜訊與短暫漏檢。"""

    def __init__(self, alpha: float = 0.55, min_hits: int = 2, max_missed: int = 2):
        self.alpha = float(alpha)
        self.min_hits = max(1, int(min_hits))
        self.max_missed = max(0, int(max_missed))
        self.tracks: List[dict] = []
        self.mat_state: Optional[dict] = None

    @staticmethod
    def _to_xywh(bbox: Tuple[int, int, int, int]) -> Tuple[float, float, float, float]:
        x1, y1, x2, y2 = bbox
        return (0.5 * (x1 + x2), 0.5 * (y1 + y2), float(max(1, x2 - x1)), float(max(1, y2 - y1)))

    @staticmethod
    def _to_xyxy(cx: float, cy: float, w: float, h: float) -> Tuple[int, int, int, int]:
        return (
            int(round(cx - 0.5 * w)),
            int(round(cy - 0.5 * h)),
            int(round(cx + 0.5 * w)),
            int(round(cy + 0.5 * h)),
        )

    def _smooth_mat(self, res: CVResult) -> Tuple[Optional[Tuple[int, int, int, int]], float]:
        if res.mat_bbox is not None:
            cx, cy, bw, bh = self._to_xywh(res.mat_bbox)
            if self.mat_state is None:
                self.mat_state = {'cx': cx, 'cy': cy, 'w': bw, 'h': bh, 'score': res.mat_score, 'hits': 1, 'missed': 0}
            else:
                a = min(1.0, max(self.alpha, 0.6))
                s = self.mat_state
                s['cx'] = a * cx + (1.0 - a) * s['cx']
                s['cy'] = a * cy + (1.0 - a) * s['cy']
                s['w'] = a * bw + (1.0 - a) * s['w']
                s['h'] = a * bh + (1.0 - a) * s['h']
                s['score'] = a * res.mat_score + (1.0 - a) * s['score']
                s['hits'] += 1
                s['missed'] = 0
            s = self.mat_state
            return self._to_xyxy(s['cx'], s['cy'], s['w'], s['h']), float(s['score'])

        if self.mat_state is not None:
            self.mat_state['missed'] += 1
            if self.mat_state['hits'] >= self.min_hits and self.mat_state['missed'] <= self.max_missed:
                self.mat_state['score'] *= 0.95
                s = self.mat_state
                return self._to_xyxy(s['cx'], s['cy'], s['w'], s['h']), float(s['score'])
            self.mat_state = None
        return None, 0.0

    def update(self, res: CVResult) -> CVResult:
        mat_bbox, mat_score = self._smooth_mat(res)
        matched_tracks = set()
        matched_dets = set()

        # 依同類別距離／IoU 配對既有軌跡
        pairs = []
        for ti, tr in enumerate(self.tracks):
            t_xyxy = (tr['cx'] - 0.5 * tr['w'], tr['cy'] - 0.5 * tr['h'], tr['cx'] + 0.5 * tr['w'], tr['cy'] + 0.5 * tr['h'])
            for di, d in enumerate(res.detections):
                if d.label != tr['label']:
                    continue
                dcx, dcy, dw, dh = self._to_xywh(d.bbox)
                dist = ((dcx - tr['cx']) ** 2 + (dcy - tr['cy']) ** 2) ** 0.5
                scale = max(dw, dh, tr['w'], tr['h'], 1.0)
                iou = _bbox_iou(t_xyxy, tuple(float(v) for v in d.bbox))
                if dist < 0.75 * scale or iou > 0.15:
                    pairs.append((dist / scale - iou, ti, di))

        pairs.sort(key=lambda item: item[0])
        a = self.alpha
        for _, ti, di in pairs:
            if ti in matched_tracks or di in matched_dets:
                continue
            matched_tracks.add(ti)
            matched_dets.add(di)
            tr = self.tracks[ti]
            d = res.detections[di]
            dcx, dcy, dw, dh = self._to_xywh(d.bbox)
            tr['cx'] = a * dcx + (1.0 - a) * tr['cx']
            tr['cy'] = a * dcy + (1.0 - a) * tr['cy']
            tr['w'] = a * dw + (1.0 - a) * tr['w']
            tr['h'] = a * dh + (1.0 - a) * tr['h']
            tr['score'] = a * d.score + (1.0 - a) * tr['score']
            tr['area'] = d.area
            tr['solidity'] = d.solidity
            tr['aspect'] = d.aspect
            tr['med_bg'] = d.med_bg
            tr['med_a'] = d.med_a
            tr['med_b'] = d.med_b
            tr['med_v'] = d.med_v
            tr['med_h'] = d.med_h
            tr['hits'] += 1
            tr['missed'] = 0

        next_tracks: List[dict] = []
        for ti, tr in enumerate(self.tracks):
            if ti in matched_tracks:
                next_tracks.append(tr)
            else:
                tr['missed'] += 1
                tr['score'] *= 0.95
                if tr['hits'] >= self.min_hits and tr['missed'] <= self.max_missed:
                    next_tracks.append(tr)

        for di, d in enumerate(res.detections):
            if di in matched_dets:
                continue
            dcx, dcy, dw, dh = self._to_xywh(d.bbox)
            next_tracks.append({
                'label': d.label,
                'cx': dcx,
                'cy': dcy,
                'w': dw,
                'h': dh,
                'score': d.score,
                'area': d.area,
                'solidity': d.solidity,
                'aspect': d.aspect,
                'med_bg': d.med_bg,
                'med_a': d.med_a,
                'med_b': d.med_b,
                'med_v': d.med_v,
                'med_h': d.med_h,
                'hits': 1,
                'missed': 0,
            })

        self.tracks = next_tracks
        out_dets: List[DrumDetection] = []
        for tr in self.tracks:
            if tr['hits'] >= self.min_hits and tr['missed'] <= self.max_missed:
                out_dets.append(
                    DrumDetection(
                        label=tr['label'],
                        score=float(tr['score']),
                        bbox=self._to_xyxy(tr['cx'], tr['cy'], tr['w'], tr['h']),
                        area=tr['area'],
                        solidity=tr['solidity'],
                        aspect=tr['aspect'],
                        med_bg=tr['med_bg'],
                        med_a=tr['med_a'],
                        med_b=tr['med_b'],
                        med_v=tr['med_v'],
                        med_h=tr['med_h'],
                    )
                )
        out_dets.sort(key=lambda d: d.score, reverse=True)
        return dataclasses.replace(res, mat_bbox=mat_bbox, mat_score=mat_score, detections=out_dets)


def _format_cli_params(p: DrumCVParams) -> str:
    return (
        f'--mat-gb-min {p.mat_gb_min} --mat-a-max {p.mat_a_max} --mat-b-min {p.mat_b_min} '
        f'--blue-h-min {p.blue_h_min} --blue-a-min {p.blue_a_min} '
        f'--blue-bg-min {p.blue_bg_min} --blue-b-max {p.blue_b_max} --blue-v-min {p.blue_v_min} '
        f'--red-a-min {p.red_a_min} --dark-v-max {p.dark_v_max} '
        f'--min-area-frac {p.min_area_frac:.4f}'
    )


def run_offline(args, params: DrumCVParams) -> int:
    import cv2

    bgr = cv2.imread(args.image)
    if bgr is None:
        print(f'無法讀取圖片：{args.image}', file=sys.stderr)
        return 1

    res = detect_drums(bgr, mode=args.mode, params=params)
    mat_info = f'OK score={res.mat_score:.2f} bbox={res.mat_bbox}' if res.mat_contours else 'NONE'
    print(f'[{args.mode}] mat={mat_info}, detections={len(res.detections)}')
    for i, d in enumerate(res.detections):
        print(
            f'  #{i + 1} {d.label:<9s} score={d.score:.2f} bbox={d.bbox} '
            f'ar={d.aspect:.2f} sol={d.solidity:.2f} '
            f'H={d.med_h:.1f} BG={d.med_bg:.1f} a={d.med_a:.1f} b={d.med_b:.1f} V={d.med_v:.1f}'
        )

    vis = draw_debug(bgr, res, show_masks=not args.no_masks)
    if args.mode == 'bottom':
        why: list = []
        blob = detect_blue_blob(bgr, params, why)
        fills = blue_fill(bgr, params, (args.aim_x, args.aim_y), blob)
        print(f'blue_blob: {blob}' if blob else f'blue_blob: 沒有（{"；".join(why) or "沒有夠藍的像素"}）')
        print('blue_fill: ' + ', '.join(f'd={b[2] - b[0]}px {f * 100:.0f}%' for f, b in fills))
        draw_blob(vis, blob)
    if args.out:
        out_dir = os.path.dirname(os.path.abspath(args.out))
        if out_dir:
            os.makedirs(out_dir, exist_ok=True)
        cv2.imwrite(args.out, vis)
        print(f'已輸出除錯圖片：{args.out}')

    if not args.no_gui:
        cv2.imshow(f'Drum CV ({args.mode})', vis)
        cv2.waitKey(0)
        cv2.destroyAllWindows()
    return 0


def _append_det(out, header, label: str, score: float, bbox: Tuple[int, int, int, int]):
    from vision_msgs.msg import Detection2D, ObjectHypothesisWithPose

    x1, y1, x2, y2 = bbox
    d = Detection2D()
    d.header = header
    d.bbox.center.position.x = float(x1 + x2) / 2.0
    d.bbox.center.position.y = float(y1 + y2) / 2.0
    d.bbox.size_x = float(x2 - x1)
    d.bbox.size_y = float(y2 - y1)
    h = ObjectHypothesisWithPose()
    h.hypothesis.class_id = label
    h.hypothesis.score = float(score)
    d.results.append(h)
    out.detections.append(d)


def run_ros(args, init_params: DrumCVParams) -> int:
    import cv2
    import numpy as np
    import rclpy
    from rcl_interfaces.msg import SetParametersResult
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CompressedImage, Image
    from vision_msgs.msg import Detection2DArray

    ROS_TUNABLE = (
        'mat_gb_min',
        'mat_a_max',
        'mat_b_min',
        'blue_h_min',
        'blue_a_min',
        'blue_bg_min',
        'blue_b_max',
        'blue_v_min',
        'red_a_min',
        'dark_v_max',
    )

    class DrumCVNode(Node):
        def __init__(self):
            super().__init__('drum_cv_detector')
            self.lock = threading.Lock()
            self.params = copy.deepcopy(init_params)
            self.latest: Dict[str, Tuple[object, CVResult, float]] = {}
            self.trackers = {
                'front': TemporalTracker(args.smooth_alpha, args.min_hits, args.hold_frames),
                'bottom': TemporalTracker(args.smooth_alpha, args.min_hits, args.hold_frames),
            }
            self.pub_det_enabled = not args.no_pub_det
            self.pub_mat_enabled = not args.no_pub_mat
            self.jpeg_quality = int(args.jpeg_quality)

            for name in ROS_TUNABLE:
                self.declare_parameter(name, int(getattr(self.params, name)))
            self.add_on_set_parameters_callback(self._on_ros_params)

            self.pub_det = self.create_publisher(Detection2DArray, args.det_topic, 10) if self.pub_det_enabled else None

            qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
            prefix = args.img_prefix.rstrip('/')
            cam_specs = [
                ('front', args.front_topic, f'{prefix}/image', f'{prefix}/image_masks/compressed'),
                ('bottom', args.bottom_topic, f'{prefix}/bottom_image', f'{prefix}/bottom_image_masks/compressed'),
            ]
            for mode, in_topic, out_topic, mask_topic in cam_specs:
                pub_raw = self.create_publisher(Image, out_topic, 1)
                pub_jpg = self.create_publisher(CompressedImage, out_topic + '/compressed', 1)
                pub_mask_jpg = self.create_publisher(CompressedImage, mask_topic, 1)
                self.create_subscription(
                    Image,
                    in_topic,
                    lambda msg, m=mode, p=(pub_raw, pub_jpg, pub_mask_jpg): self.on_image(msg, m, p),
                    qos,
                )
                self.get_logger().info(f'subscribed {mode}: {in_topic} -> {out_topic} (+ {mask_topic})')

            self.counts = {'front': 0, 'bottom': 0}
            self.create_timer(5.0, self._report)

        def _on_ros_params(self, updates):
            with self.lock:
                cand = copy.deepcopy(self.params)
                for p in updates:
                    if p.name in ROS_TUNABLE:
                        try:
                            val = int(p.value)
                        except (TypeError, ValueError):
                            return SetParametersResult(successful=False, reason=f'{p.name} 必須是整數')
                        if val < 0 or val > 255:
                            return SetParametersResult(successful=False, reason=f'{p.name} 須在 0~255 之間')
                        setattr(cand, p.name, val)
                self.params = cand
            return SetParametersResult(successful=True)

        def get_params(self) -> DrumCVParams:
            with self.lock:
                return copy.deepcopy(self.params)

        def set_params(self, new_params: DrumCVParams):
            with self.lock:
                self.params = copy.deepcopy(new_params)

        def _pub_jpeg(self, pub, img, header):
            ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
            if not ok:
                return
            jm = CompressedImage()
            jm.header = header
            jm.format = 'bgr8; jpeg compressed bgr8'
            jm.data.frombytes(buf.tobytes())
            pub.publish(jm)

        def on_image(self, msg: Image, mode: str, pubs):
            if msg.encoding not in ('rgb8', 'bgr8'):
                self.get_logger().warn(f'unsupported encoding {msg.encoding}', throttle_duration_sec=5.0)
                return

            arr = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, : msg.width * 3]
            arr = arr.reshape(msg.height, msg.width, 3)
            bgr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else np.ascontiguousarray(arr)

            params = self.get_params()
            raw_res = detect_drums(bgr, mode=mode, params=params, mat_only=args.mat_only)
            color = args.mat_only and mode == 'bottom'
            blob = detect_blue_blob(bgr, params) if color else None
            fills = blue_fill(bgr, params, (args.aim_x, args.aim_y), blob) if color else []
            self.counts[mode] += 1

            with self.lock:
                res = self.trackers[mode].update(raw_res)
                self.latest[mode] = (bgr, res, time.time())

            if self.pub_det is not None:
                out = Detection2DArray()
                out.header = msg.header
                if self.pub_mat_enabled and res.mat_bbox is not None:
                    _append_det(out, msg.header, 'target_mat', res.mat_score, res.mat_bbox)
                for det in res.detections:
                    _append_det(out, msg.header, det.label, det.score, det.bbox)
                for frac, box in fills:         # score 是藍色的比例，框是圓圈
                    _append_det(out, msg.header, 'blue_fill', frac, box)
                if blob is not None:            # 沒看到就不發；這支程式有沒有在跑看 blue_fill（每幀都有）
                    _append_det(out, msg.header, 'blue_blob', blob.score, blob.bbox)
                self.pub_det.publish(out)

            pub_raw, pub_jpg, pub_mask_jpg = pubs
            want_raw = pub_raw.get_subscription_count() > 0
            want_jpg = pub_jpg.get_subscription_count() > 0
            want_mask = pub_mask_jpg.get_subscription_count() > 0
            if want_raw or want_jpg:
                vis = draw_debug(bgr, res, show_masks=False)
                draw_fill(vis, fills)
                draw_blob(vis, blob)
                if want_raw:
                    m = Image()
                    m.header = msg.header
                    m.height, m.width = vis.shape[:2]
                    m.encoding = 'bgr8'
                    m.step = m.width * 3
                    m.data.frombytes(vis.tobytes())
                    pub_raw.publish(m)
                if want_jpg:
                    self._pub_jpeg(pub_jpg, vis, msg.header)
            if want_mask:
                self._pub_jpeg(pub_mask_jpg, build_mask_vis(bgr, res), msg.header)

        def _report(self):
            f_fps = self.counts['front'] / 5.0
            b_fps = self.counts['bottom'] / 5.0
            self.counts['front'] = 0
            self.counts['bottom'] = 0
            self.get_logger().info(f'front {f_fps:.1f} fps, bottom {b_fps:.1f} fps')

    rclpy.init()
    node = DrumCVNode()

    if args.headless:
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
        return 0

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    win_params = 'CV Params'
    win_front = 'Front Camera CV'
    win_bottom = 'Bottom Camera CV'
    cv2.namedWindow(win_params, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win_params, 420, 420)
    cv2.namedWindow(win_front, cv2.WINDOW_NORMAL)
    cv2.namedWindow(win_bottom, cv2.WINDOW_NORMAL)

    def _noop(_val):
        return

    cv2.createTrackbar('mat_gb_min', win_params, init_params.mat_gb_min, 80, _noop)
    cv2.createTrackbar('mat_a_max', win_params, init_params.mat_a_max, 140, _noop)
    cv2.createTrackbar('mat_b_min', win_params, init_params.mat_b_min, 150, _noop)
    cv2.createTrackbar('blue_h_min', win_params, init_params.blue_h_min, 120, _noop)
    cv2.createTrackbar('blue_a_min', win_params, init_params.blue_a_min, 160, _noop)
    cv2.createTrackbar('blue_bg_min', win_params, init_params.blue_bg_min, 80, _noop)
    cv2.createTrackbar('blue_b_max', win_params, init_params.blue_b_max, 140, _noop)
    cv2.createTrackbar('blue_v_min', win_params, init_params.blue_v_min, 160, _noop)
    cv2.createTrackbar('red_a_min', win_params, init_params.red_a_min, 170, _noop)
    cv2.createTrackbar('dark_v_max', win_params, init_params.dark_v_max, 160, _noop)
    cv2.createTrackbar('min_area_p10', win_params, int(round(init_params.min_area_frac * 1000)), 50, _noop)

    show_masks = not args.no_masks
    print('OpenCV 視窗操作：q/Esc 離開 | m 切換遮罩 | p 印出目前參數 | s 存截圖')

    try:
        while rclpy.ok():
            p = copy.deepcopy(init_params)
            p.mat_gb_min = cv2.getTrackbarPos('mat_gb_min', win_params)
            p.mat_a_max = cv2.getTrackbarPos('mat_a_max', win_params)
            p.mat_b_min = cv2.getTrackbarPos('mat_b_min', win_params)
            p.blue_h_min = cv2.getTrackbarPos('blue_h_min', win_params)
            p.blue_a_min = cv2.getTrackbarPos('blue_a_min', win_params)
            p.blue_bg_min = cv2.getTrackbarPos('blue_bg_min', win_params)
            p.blue_b_max = cv2.getTrackbarPos('blue_b_max', win_params)
            p.blue_v_min = cv2.getTrackbarPos('blue_v_min', win_params)
            p.red_a_min = cv2.getTrackbarPos('red_a_min', win_params)
            p.dark_v_max = cv2.getTrackbarPos('dark_v_max', win_params)
            area_p10 = max(1, cv2.getTrackbarPos('min_area_p10', win_params))
            p.min_area_frac = area_p10 / 1000.0
            p.bottom_min_area_frac = max(p.min_area_frac, 2.0 * area_p10 / 1000.0)
            node.set_params(p)

            with node.lock:
                snap_front = node.latest.get('front')
                snap_bottom = node.latest.get('bottom')

            if snap_front is not None:
                bgr_f, res_f, _ = snap_front
                cv2.imshow(win_front, draw_debug(bgr_f, res_f, show_masks=show_masks))
            if snap_bottom is not None:
                bgr_b, res_b, _ = snap_bottom
                cv2.imshow(win_bottom, draw_debug(bgr_b, res_b, show_masks=show_masks))

            key = cv2.waitKey(30) & 0xFF
            if key in (ord('q'), 27):
                break
            if key == ord('m'):
                show_masks = not show_masks
            elif key == ord('p'):
                print(f'\n[目前參數] {_format_cli_params(p)}\n', flush=True)
            elif key == ord('s'):
                os.makedirs(args.save_dir, exist_ok=True)
                ts = time.strftime('%Y%m%d_%H%M%S')
                for cam_name, snap in (('front', snap_front), ('bottom', snap_bottom)):
                    if snap is None:
                        continue
                    bgr_i, res_i, _ = snap
                    raw_path = os.path.join(args.save_dir, f'{ts}_{cam_name}_raw.png')
                    dbg_path = os.path.join(args.save_dir, f'{ts}_{cam_name}_dbg.png')
                    cv2.imwrite(raw_path, bgr_i)
                    cv2.imwrite(dbg_path, draw_debug(bgr_i, res_i, show_masks=show_masks))
                    print(f'已存截圖：{dbg_path}', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        print(f'\n[結束時參數] {_format_cli_params(node.get_params())}')
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


def build_arg_parser() -> argparse.ArgumentParser:
    d = DrumCVParams()
    ap = argparse.ArgumentParser(description='傳統 CV 綠色地毯與紅／藍桶子辨識工具')
    ap.add_argument('--image', help='離線單圖測試路徑（不啟動 ROS 2）')
    ap.add_argument('--mode', choices=('front', 'bottom'), default='front', help='離線測試的視角模式')
    ap.add_argument('--out', help='離線測試輸出除錯圖路徑')
    ap.add_argument('--no-gui', action='store_true', help='離線測試時不開視窗')
    ap.add_argument('--no-masks', action='store_true', help='不並排顯示遮罩圖')

    ap.add_argument('--front-topic', default='/camera/camera/color/image_raw', help='前視影像 topic')
    ap.add_argument('--bottom-topic', default='/bottom_camera/image_raw', help='底部影像 topic')
    ap.add_argument('--mat-only', action='store_true',
                    help='只找綠墊、不找桶子，預設改發到 /detections/mat，可以跟 RF-DETR 同時開')
    ap.add_argument('--aim-x', type=float, default=0.0,
                    help='電磁鐵正下方在底部畫面的位置（中央 0、右緣 +1），藍色比例的圓心。要跟 drop_ball_color 的 aim_x 一樣')
    ap.add_argument('--aim-y', type=float, default=0.0, help='同上，下緣 +1。要跟 drop_ball_color 的 aim_y 一樣')
    ap.add_argument('--det-topic', help='發布 Detection2DArray 的 topic（預設 /detections，--mat-only 時 /detections/mat）')
    ap.add_argument('--img-prefix', help='發布除錯影像的 topic 前綴（預設同 --det-topic 的預設）')
    ap.add_argument('--no-pub-det', action='store_true', help='只顯示畫面，不發布 /detections')
    ap.add_argument('--no-pub-mat', action='store_true', help='不在 /detections 內發布 target_mat 框')
    ap.add_argument('--headless', action='store_true', help='不開 OpenCV 視窗，僅以 ROS 節點執行')
    ap.add_argument('--jpeg-quality', type=int, default=80, help='壓縮除錯影像品質')
    ap.add_argument('--save-dir', default='/tmp/drum_cv_snaps', help='按 s 儲存截圖的資料夾')

    ap.add_argument('--mat-gb-min', type=int, default=d.mat_gb_min)
    ap.add_argument('--mat-a-max', type=int, default=d.mat_a_max)
    ap.add_argument('--mat-b-min', type=int, default=d.mat_b_min)
    ap.add_argument('--blue-h-min', type=int, default=d.blue_h_min)
    ap.add_argument('--blue-a-min', type=int, default=d.blue_a_min)
    ap.add_argument('--blue-bg-min', type=int, default=d.blue_bg_min)
    ap.add_argument('--blue-b-max', type=int, default=d.blue_b_max)
    ap.add_argument('--blue-v-min', type=int, default=d.blue_v_min)
    ap.add_argument('--red-a-min', type=int, default=d.red_a_min)
    ap.add_argument('--dark-v-max', type=int, default=d.dark_v_max)
    ap.add_argument('--min-area-frac', type=float, default=d.min_area_frac)
    ap.add_argument('--smooth-alpha', type=float, default=0.55, help='多幀 EMA 平滑係數（0~1，越大越即時）')
    ap.add_argument('--min-hits', type=int, default=2, help='連續命中幾幀才發布桶子偵測')
    ap.add_argument('--hold-frames', type=int, default=2, help='已確認目標短暫漏檢時最多保留幾幀')
    return ap


def main() -> int:
    args = build_arg_parser().parse_args()
    default_topic = '/detections/mat' if args.mat_only else '/detections'
    args.det_topic = args.det_topic or default_topic
    args.img_prefix = args.img_prefix or default_topic
    params = DrumCVParams(
        mat_gb_min=args.mat_gb_min,
        mat_a_max=args.mat_a_max,
        mat_b_min=args.mat_b_min,
        blue_h_min=args.blue_h_min,
        blue_a_min=args.blue_a_min,
        blue_bg_min=args.blue_bg_min,
        blue_b_max=args.blue_b_max,
        blue_v_min=args.blue_v_min,
        red_a_min=args.red_a_min,
        dark_v_max=args.dark_v_max,
        min_area_frac=args.min_area_frac,
        bottom_min_area_frac=max(args.min_area_frac, 2.0 * args.min_area_frac),
    )
    if args.image:
        return run_offline(args, params)
    return run_ros(args, params)


if __name__ == '__main__':
    raise SystemExit(main())
