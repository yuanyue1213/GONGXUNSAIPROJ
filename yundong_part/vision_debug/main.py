# -*- coding: utf-8 -*-
"""v1调试视觉：单独上传此main.py，配合“机器人调试 v1”App。

UART2 B0=TX/B1=RX，115200；只响应STM32的CAM指令，不控制电机。
TABLE单物块、RING三环、OCCUPIED堆叠、PARALLEL平行、QR二维码。
无任务或收到对应ACK后只预览，不执行检测。空闲长按1.5秒进入HSV标定。
检测算法取自当前v2；本文件可独立运行，不依赖原main.py或辅助脚本。
"""
import json
import math
import os
import re
import time
import traceback
import cv2
import numpy as np

WIDTH, HEIGHT = 512, 320
WORK_WIDTH = 384
PROCESS_INTERVAL = .10
VISION_BUILD = "20261112-v1-debug"
ERROR_LOG_PATH = os.path.expanduser("~/vision_debug_error.log")
FOOTER_HEIGHT = 160
CAMERA_UART_DEVICE = "/dev/ttyS2"
CAMERA_UART_PINS = None
TASK_LIGHT_PIN, TASK_LIGHT_GPIO = "B3", "GPIOB3"
QR_CAMERA_DEVICE = 0
RAW_PICK_POINT = (256., 160.)
CONFIG_PATH = os.path.expanduser("~/vision_reference_config.json")
DEFAULT_CONFIG_PATH = os.path.expanduser("~/hsv_thresholds.json")
COLORS = {1: "red", 2: "yellow", 3: "blue", 4: "green", 5: "black", 6: "light_blue"}
DEFAULT_ROIS = {"OCCUPIED": [12, 12, 500, 308], "RING": [12, 12, 500, 308]}
KERNEL = np.ones((3, 3), np.uint8)
BLACK_KERNEL = np.ones((5, 5), np.uint8)
RING_MIN_DIAMETER, RING_MAX_DIAMETER = 12, 150
RING_MIN_AXIS_RATIO, RING_MAX_FIT_ERROR = .40, .09
RING_MIN_LEVELS, RING_MIN_RADIUS_SPAN = 3, 1.20



DEFAULT_HSV_CENTER = {
    "light_blue": (95, 200, 230), "blue": (120, 210, 145),
    "yellow": (30, 225, 220), "green": (60, 220, 200),
    "black": (0, 0, 25), "red": (0, 225, 220),
}


DEFAULT_HSV_TOL = {
    "light_blue": (10, 60, 60), "blue": (10, 60, 60),
    "yellow": (10, 60, 60), "green": (10, 60, 60),
    "black": (90, 255, 40), "red": (10, 60, 60),
}


def defaults():
    return {"version": 1,
            "rois": {k: list(v) for k, v in DEFAULT_ROIS.items()}}


def validate_config(cfg):
    if cfg.get("version") != 1:
        raise ValueError("config version")
    for mode in DEFAULT_ROIS:
        x0, y0, x1, y1 = cfg["rois"][mode]
        if (any(type(v) is not int for v in (x0, y0, x1, y1)) or
                not 0 <= x0 < x1 <= WIDTH or not 0 <= y0 < y1 <= HEIGHT):
            raise ValueError("ROI " + mode)
    # 忽略旧material_offset及旧HSV字段，坐标直接使用原图像识别结果。
    return {"version": 1,
            "rois": {mode: cfg["rois"][mode] for mode in DEFAULT_ROIS}}


def load_config(path=CONFIG_PATH):
    if not os.path.exists(path):
        return defaults(), "DEFAULT ROI / SHARED HSV"
    # An invalid saved config stops startup; never silently replace a tuned gate.
    with open(path, "r", encoding="utf-8") as handle:
        return validate_config(json.load(handle)), "SAVED ROI / SHARED HSV"


def valid_code(text):
    groups = text.split("+")
    return (len(groups) == 4 and all(len(g) == 3 for g in groups)
            and all(c in "123456" for c in groups[0]+groups[2])
            and len(set(groups[0])) == 3 and set(groups[0]) == set(groups[2])
            and all(sorted(groups[i]) == list("123") for i in (1, 3)))


def triple(target):
    text = str(target)
    return tuple(int(c) for c in text) if len(text) == 3 and len(set(text)) == 3 and all(c in "123456" for c in text) else None


def parse_request(line):
    f = line.split(",")
    if (len(f) > 2 and f[0] == "CAM" and
            f[2] not in ("QR", "IDLE", "TABLE", "RING", "OCCUPIED", "PARALLEL")):
        return None  # v1只调试校准及二维码，不接收PICK/NEAR业务。
    if len(f) == 2 and f[0] == "ACK" and re.fullmatch(r"[0-9]{1,10}", f[1]):
        req = int(f[1])
        return (req, "ACK", 0) if 1 <= req <= 0xFFFFFFFF else None
    if len(f) not in (3, 4, 6) or f[0] != "CAM" or not re.match(r"^[0-9]{1,10}$", f[1]):
        return None
    req = int(f[1])
    if not 1 <= req <= 0xFFFFFFFF:
        return None
    mode = f[2]
    if len(f) == 3:
        return (req, mode, 0) if mode in ("QR", "IDLE") else None
    if not re.match(r"^[0-9]{1,3}$", f[3]):
        return None
    target = int(f[3])
    if mode in ("TABLE", "OCCUPIED") or (mode == "PARALLEL" and target != 2):
        if triple(target) is None:
            return None
    elif mode not in ("RING", "PARALLEL") or not 1 <= target <= 3:
        return None
    if len(f) == 4:
        return req, mode, target
    if mode not in ("TABLE", "OCCUPIED"):
        return None
    if any(not re.match(r"^[0-9]{1,3}(\.[0-9])?$", value) for value in f[4:]):
        return None
    x, y = map(float, f[4:])
    return (req, mode, target, x, y) if 0 <= x < WIDTH and 0 <= y < HEIGHT else None


class LineReceiver:
    def __init__(self):
        self.pending = bytearray()
        self.dropping = False
        self.accepted = 0
        self.rejected = 0
        self.last_data = b""
        self.last_command = ""

    def feed(self, data):
        requests = []
        if data:
            self.last_data = bytes(data[-16:])
        for byte in data or b"":
            if byte == 10:
                request = None
                if not self.dropping:
                    try:
                        request = parse_request(self.pending.decode("ascii").rstrip("\r"))
                    except UnicodeError:
                        request = None
                    if request is not None:
                        self.last_command = self.pending.decode("ascii").rstrip("\r")
                        self.accepted += 1
                        requests.append(request)
                if request is None and (self.pending or self.dropping):
                    self.rejected += 1
                    print("CAM RX rejected:", bytes(self.pending), "overflow:", self.dropping)
                self.pending.clear()
                self.dropping = False
            elif not self.dropping:
                if len(self.pending) >= 63:
                    self.pending.clear()
                    self.dropping = True
                else:
                    self.pending.append(byte)
        return requests


class Stable:
    def __init__(self, frames=3, tolerance=2.0):
        self.frames, self.tolerance = frames, tolerance
        self.reset()

    def reset(self):
        self.samples = []

    def update(self, value):
        if value is None:
            self.reset()
            return None
        if self.samples:
            old = self.samples[-1]
            different = (old != value) if isinstance(value, str) else np.max(np.linalg.norm(
                np.asarray(value).reshape(-1, 2)-np.mean(self.samples, axis=0).reshape(-1, 2), axis=1)) > self.tolerance
            if different:
                self.reset()
        self.samples.append(value)
        self.samples = self.samples[-self.frames:]
        if len(self.samples) < self.frames:
            return None
        return value if isinstance(value, str) else np.mean(self.samples, axis=0)


def ellipse_fit(contour):
    if len(contour) < 5:
        return None
    points = np.ascontiguousarray(contour[::max(1, len(contour)//80)], dtype=np.float32)
    if len(points) < 5:
        return None
    try:
        ellipse = cv2.fitEllipse(points)
    except cv2.error:
        return None
    (x, y), (a, b), angle = ellipse
    if not all(math.isfinite(v) for v in (x, y, a, b, angle)) or min(a, b) < 4:
        return None
    delta = points.reshape(-1, 2)-np.array([x, y])
    theta = math.radians(angle)
    u = (delta[:, 0]*math.cos(theta)+delta[:, 1]*math.sin(theta))/(a/2)
    v = (-delta[:, 0]*math.sin(theta)+delta[:, 1]*math.cos(theta))/(b/2)
    error = float(np.mean(np.abs(np.hypot(u, v)-1)))
    return ellipse, error


def base_center(contour):
    """Bounded fitting: complete contour + two lower arcs; no exhaustive arc search.

    Prefer the lower base ellipse for a stepped cylinder. If no credible arc
    exists, return None instead of substituting an unrelated blob centroid.
    """
    x, y, w, h = cv2.boundingRect(contour)
    fits = []
    for index, part in enumerate((contour, contour[contour[:, 0, 1] >= y+h*.50], contour[contour[:, 0, 1] >= y+h*.65])):
        result = ellipse_fit(part)
        if result is None:
            continue
        ((cx, cy), (a, b), angle), error = result
        minor, major = min(a, b), max(a, b)
        fill = abs(cv2.contourArea(contour))/(math.pi*a*b/4)
        if (error > .11 or minor/major < .40 or not .65*w <= major <= 1.35*w
                or not x <= cx <= x+w or not y <= cy <= y+h or b > h*2
                or not .55 <= fill <= 3.5):
            continue
        # The ellipse's image-bottom must coincide with the object's bottom.
        theta = math.radians(angle)
        extent = math.hypot(a*.5*math.sin(theta), b*.5*math.cos(theta))
        bottom_error = abs(cy+extent-(y+h-1))/max(w, 1)
        if bottom_error > .18:
            continue
        if index == 0 and error < .04 and bottom_error < .08:
            return cx, cy
        fits.append((error+bottom_error*.5, (cx, cy)))
    return min(fits, key=lambda item: item[0])[1] if fits else None


def ring_refine_edge(gray, ellipse, contour):
    """在灰度原图沿椭圆法线插值边缘，再用浮点边缘点拟合。"""
    (cx,cy),(a,b),angle=ellipse
    points=contour.reshape(-1,2).astype(np.float32)
    points=points[::max(1,int(np.ceil(len(points)/96)))]
    co,si=np.cos(np.deg2rad(angle)),np.sin(np.deg2rad(angle))
    delta=points-np.array([cx,cy])
    u=delta[:,0]*co+delta[:,1]*si
    v=-delta[:,0]*si+delta[:,1]*co
    nx,ny=u/(a*a),v/(b*b)
    normals=np.column_stack((nx*co-ny*si,nx*si+ny*co))
    normals/=np.maximum(np.linalg.norm(normals,axis=1)[:,None],1e-6)
    # 环线较密，只搜索邻近边缘，避免跳到相邻环线。
    offsets=np.arange(-2.0,2.01,0.5,dtype=np.float32)
    locations=points[:,None,:]+normals[:,None,:]*offsets[None,:,None]
    valid=(locations[:,:,0].min(axis=1)>=0)&(locations[:,:,1].min(axis=1)>=0)
    valid&=(locations[:,:,0].max(axis=1)<gray.shape[1]-1)&(locations[:,:,1].max(axis=1)<gray.shape[0]-1)
    samples=cv2.remap(gray,locations[:,:,0].astype(np.float32),
                     locations[:,:,1].astype(np.float32),cv2.INTER_LINEAR).astype(np.float32)
    gradients=np.abs(samples[:,2:]-samples[:,:-2])
    peak=np.argmax(gradients,axis=1)
    valid&=(peak>0)&(peak<gradients.shape[1]-1)
    rows=np.arange(len(points)); safe=np.clip(peak,1,gradients.shape[1]-2)
    left=gradients[rows,safe-1]; middle=gradients[rows,safe]; right=gradients[rows,safe+1]
    denominator=left-2*middle+right
    valid&=(middle>=8)&(denominator<-1e-3)
    correction=np.clip(0.5*(left-right)/np.minimum(denominator,-1e-3),-0.5,0.5)
    shift=offsets[safe+1]+0.5*correction
    refined=(points+normals*shift[:,None])[valid].astype(np.float32)
    if len(refined)<12:
        return ellipse
    # 保留原来的完整环线覆盖要求。
    bins=np.floor((np.arctan2(v[valid]/b,u[valid]/a)+np.pi)*16/(2*np.pi)).astype(int)%16
    if len(np.unique(bins))<14:
        return ellipse
    fitted=cv2.fitEllipse(refined.reshape(-1,1,2))
    (fx,fy),(fa,fb),_=fitted
    if np.hypot(fx-cx,fy-cy)>1.5 or not 0.9<fa/a<1.1 or not 0.9<fb/b<1.1:
        return ellipse
    return fitted


def ring_candidate(contour):
    """只接受覆盖完整椭圆且拟合误差较小的轮廓，过滤数字/胶带。"""
    if len(contour) < 12:
        return None
    ellipse = cv2.fitEllipse(contour)
    (cx, cy), (a, b), angle = ellipse
    minor, major = min(a, b), max(a, b)
    if not RING_MIN_DIAMETER <= minor <= major <= RING_MAX_DIAMETER:
        return None
    if minor / major < RING_MIN_AXIS_RATIO:
        return None
    area = abs(cv2.contourArea(contour))
    fill = area / (np.pi * a * b / 4.0)
    if not 0.78 <= fill <= 1.18:
        return None
    points = contour.reshape(-1, 2).astype(np.float32)
    delta = points - np.array([cx, cy], dtype=np.float32)
    theta = np.deg2rad(angle)
    u = (delta[:, 0] * np.cos(theta) + delta[:, 1] * np.sin(theta)) / (a / 2)
    v = (-delta[:, 0] * np.sin(theta) + delta[:, 1] * np.cos(theta)) / (b / 2)
    error = float(np.mean(np.abs(np.sqrt(u * u + v * v) - 1)))
    if error > RING_MAX_FIT_ERROR:
        return None
    # 至少覆盖 16 个角度区间中的 14 个，拒绝局部圆弧拟合出的假椭圆。
    bins = np.floor((np.arctan2(v, u) + np.pi) * 16 / (2 * np.pi)).astype(int) % 16
    if len(np.unique(bins)) < 14:
        return None
    return {"center": np.array([cx, cy]), "radius": (a + b) / 4,
            "ellipse": ellipse, "error": error, "ratio": minor / major,
            "contour":contour}


def ring_groups(candidates):
    groups = []
    for candidate in sorted(candidates, key=lambda item: item["error"]):
        matched = None
        for group in groups:
            anchor = group[0]
            tolerance = max(3.0, min(anchor["radius"], candidate["radius"]) * 0.12)
            if (np.linalg.norm(candidate["center"] - anchor["center"]) <= tolerance
                    and abs(candidate["ratio"] - anchor["ratio"]) <= 0.15):
                matched = group
                break
        if matched is None:
            groups.append([candidate])
        else:
            matched.append(candidate)
    targets = []
    for group in groups:
        # 内外边界距离很近，不将同一条粗线的两侧算作两层环。
        levels = []
        for candidate in sorted(group, key=lambda item: item["radius"]):
            if not levels or candidate["radius"] - levels[-1]["radius"] >= max(2.0, candidate["radius"] * 0.06):
                levels.append(candidate)
            elif candidate["error"] < levels[-1]["error"]:
                levels[-1] = candidate
        if len(levels) < RING_MIN_LEVELS:
            continue
        if levels[-1]["radius"] / levels[0]["radius"] < RING_MIN_RADIUS_SPAN:
            continue
        weights = np.array([1 / (0.02 + item["error"]) for item in levels])
        center = np.average([item["center"] for item in levels], axis=0, weights=weights)
        targets.append({"center": center, "radius": levels[-1]["radius"],
                        "levels": levels, "score": len(levels)})
    return targets


class Detector:
    def __init__(self, cfg, hsv_source=None):
        self.cfg = cfg
        self.ring_centers = []
        # 与 TABLE 共用同一对象，触屏修改和中断后的重新加载立即生效。
        self.hsv_source = hsv_source if hsv_source is not None else ColorThresholds()

    def crop(self, bgr, mode):
        x0, y0, x1, y1 = (0, 0, WIDTH, HEIGHT) if mode == "TABLE" else self.cfg["rois"][mode]
        # 圆环细线间隔小，保留原始像素，避免缩小后相邻环线粘连。
        scale = 1. if mode == "RING" else min(1., WORK_WIDTH/(x1-x0))
        crop = bgr[y0:y1, x0:x1]
        width, height = max(1, round((x1-x0)*scale)), max(1, round((y1-y0)*scale))
        if crop.shape[:2] != (height, width):
            crop = cv2.resize(crop, (width, height), interpolation=cv2.INTER_AREA)
        return crop, (x0, y0), ((x1-x0)/width, (y1-y0)/height)

    def materials(self, bgr, mode, colors):
        crop, origin, scale = self.crop(bgr, mode)
        source = self.hsv_source
        if not all(COLORS[color] in source.calibrated for color in colors):
            return []
        blur = cv2.GaussianBlur(crop, (5, 5), 0)
        hsv = cv2.cvtColor(blur, cv2.COLOR_BGR2HSV)
        def color_mask(color):
            name = COLORS[color]
            center, tol = source.centers[name], source.tolerances[name]
            return hsv_mask(hsv, center, tol)
        objects = []
        for color in colors:
            mask = color_mask(color)
            if color in (3, 6) and COLORS[9-color] in source.calibrated:
                # Blue/sky-blue can overlap after manual sampling. Ambiguous
                # pixels belong to neither; never label the same block twice.
                mask &= cv2.bitwise_not(color_mask(9-color))
            # 黑色物料有实心区域，圆环只有细线：先去细线，避免外环包住物料轮廓。
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, BLACK_KERNEL if color == 5 else KERNEL)
            if color != 5:
                mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, KERNEL)
            solid = cv2.distanceTransform(mask, cv2.DIST_L2, 3) if color == 5 else None
            # 黑色保留轮廓层级，才能找到圆环内部的实心物料；闭运算会连上细环。
            contours, hierarchy = cv2.findContours(mask, cv2.RETR_TREE if color == 5 else cv2.RETR_EXTERNAL,
                                                  cv2.CHAIN_APPROX_NONE)[-2:]
            # Area/border filter BEFORE the candidate cap: large dark backgrounds
            # must not displace a real small black cylinder.
            eligible = []
            for index, contour in enumerate(contours):
                area = cv2.contourArea(contour)*scale[0]*scale[1]
                x, y, w, h = cv2.boundingRect(contour)
                if (not 70 <= area <= 14000 or min(w, h) < 6 or max(w, h)/min(w, h) > 3
                        or x <= 0 or y <= 0 or x+w >= mask.shape[1] or y+h >= mask.shape[0]):
                    continue
                if color == 5:
                    # 圆环断片也可能近似椭圆，但没有物料那样宽的实心内核。
                    if solid[y:y+h, x:x+w].max() < max(5., max(w, h)*.20):
                        continue
                    parent, depth = hierarchy[0][index][3], 0
                    while parent >= 0:
                        depth += 1
                        parent = hierarchy[0][parent][3]
                    if depth % 2:  # 白色孔洞不是黑色物料。
                        continue
                    child, holes = hierarchy[0][index][2], 0.
                    while child >= 0:
                        holes += cv2.contourArea(contours[child])*scale[0]*scale[1]
                        child = hierarchy[0][child][0]
                    if holes > area*.20:  # 排除空心环，允许实物上的少量高光。
                        continue
                eligible.append((area, contour))
            for area, contour in sorted(eligible, key=lambda c: c[0], reverse=True)[:6]:
                center = base_center(contour)
                if center is None:
                    continue
                center = (origin[0]+center[0]*scale[0], origin[1]+center[1]*scale[1])
                if not 0 <= center[0] < WIDTH or not 0 <= center[1] < HEIGHT:
                    continue
                objects.append({"color": color, "center": center, "area": area})
        return objects

    def rings(self, bgr):
        crop, origin, scale = self.crop(bgr, "RING")
        gray = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
        # circle_v2的两种分割独立分组，不混合重复轮廓；不模糊原图密集细环。
        masks = (cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY_INV | cv2.THRESH_OTSU)[1],
                 cv2.adaptiveThreshold(gray, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
                                       cv2.THRESH_BINARY_INV, 31, 7))
        self.ring_centers = []
        best, best_score = None, -1
        for mask in masks:
            contours = cv2.findContours(mask, cv2.RETR_TREE, cv2.CHAIN_APPROX_NONE)[-2]
            eligible = [c for c in contours if 30 <= abs(cv2.contourArea(c)) <= 20000]
            candidates = []
            for contour in sorted(eligible, key=lambda c: abs(cv2.contourArea(c)), reverse=True)[:128]:
                candidate = ring_candidate(contour)
                if candidate is not None:
                    candidates.append(candidate)
            targets = sorted(ring_groups(candidates), key=lambda t: t["center"][0])
            centers = [np.array(origin)+t["center"]*scale for t in targets]
            if len(centers) > len(self.ring_centers):
                self.ring_centers = centers
            # 不恢复circle_v2的共线/等间距检查；多于三个仍视为歧义。
            score = sum(t["score"] for t in targets)
            if len(targets) == 3 and score > best_score:
                best, best_score = targets, score
        if best is None:
            return None
        # 只细化最终三个靶标，避免对全部背景轮廓做插值。
        centers = []
        for target in best:
            levels = target["levels"]
            refined = [ring_refine_edge(gray, level["ellipse"], level["contour"])[0] for level in levels]
            weights = [1/(.02+level["error"]) for level in levels]
            center = np.average(refined, axis=0, weights=weights)
            centers.append(np.array(origin)+center*scale)
        self.ring_centers = centers
        return np.array(centers)


def unique_triple(objects, colors):
    selected = []
    for color in colors:
        matches = [o for o in objects if o["color"] == color]
        if len(matches) != 1:
            return None
        selected.append(matches[0])
    points = np.array([o["center"] for o in selected])
    if any(np.linalg.norm(points[i]-points[j]) < 18 for i in range(3) for j in range(i)):
        return None
    if max(o["area"] for o in selected) > min(o["area"] for o in selected)*3.5:
        return None
    return selected


def occupied_points(objects, colors):
    """colors按二维码第一批工位左中右排列；只缺一种颜色时按等间距补点。"""
    selected = [[o for o in objects if o["color"] == color] for color in colors]
    if any(len(matches) > 1 for matches in selected):
        return None, None  # 同色多候选有歧义，不能凭空选一个。
    seen = [i for i, matches in enumerate(selected) if matches]
    if len(seen) == 3:
        group = unique_triple(objects, colors)
        return (np.array(sorted((o["center"] for o in group), key=lambda p: p[0])), None) if group else (None, None)
    if len(seen) != 2:
        return None, None
    i, j = seen
    a, b = selected[i][0], selected[j][0]
    pa, pb = np.asarray(a["center"], dtype=float), np.asarray(b["center"], dtype=float)
    if np.linalg.norm(pb-pa) < 18 or max(a["area"], b["area"]) > min(a["area"], b["area"])*3.5:
        return None, None
    step = (pb-pa)/(j-i)
    if step[0] <= 0:
        return None, None  # 两色左右次序与已知工位不符时不推算。
    points = np.array([pa+(slot-i)*step for slot in range(3)])
    return points, next(slot for slot in range(3) if slot not in seen)


def hsv_mask(hsv, center, tolerance):
    """H按180环绕，S/V按0..255判断；红色可跨越H=0。"""
    center, tolerance = np.asarray(center, np.float32), np.asarray(tolerance, np.float32)
    lower = np.maximum(center[1:]-tolerance[1:], 0)
    upper = np.minimum(center[1:]+tolerance[1:], 255)
    mask = cv2.inRange(hsv[:, :, 1:], lower, upper)
    hue_distance = np.abs(hsv[:, :, 0].astype(np.float32)-center[0])
    hue_distance = np.minimum(hue_distance, 180.-hue_distance)
    mask[hue_distance > tolerance[0]] = 0
    return mask


def sample_hsv(bgr):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV).astype(np.float32)
    # H是环形量：179与1的中心在0附近，不能直接平均成90。
    angles = hsv[:, :, 0]*(math.tau/180.)
    weights = hsv[:, :, 1]
    hue = math.atan2(float(np.sum(np.sin(angles)*weights)),
                     float(np.sum(np.cos(angles)*weights))) % math.tau
    center = np.array([hue*180./math.tau, float(np.mean(hsv[:, :, 1])),
                       float(np.mean(hsv[:, :, 2]))], np.float32)
    center[0] %= 180.
    return center


def _valid_triplet(obj, positive=False):
    try:
        a = np.asarray(obj, dtype=np.float32)
        if a.shape != (3,) or not bool(np.all(np.isfinite(a))):
            return None
        if positive and not bool(np.all(a >= 1.0)):
            return None
        return a
    except (TypeError, ValueError):
        return None


def load_hsv_thresholds(path=DEFAULT_CONFIG_PATH):
    """返回 HSV_CENTER, HSV_TOL, calibrated_colors。

    没有文件时返回原始预设值，但 calibrated_colors 为空：不会误判为已标定。
    """
    centers = {k: np.array(v, dtype=np.float32)
               for k, v in DEFAULT_HSV_CENTER.items()}
    tolerances = {k: np.array(v, dtype=np.float32)
                  for k, v in DEFAULT_HSV_TOL.items()}
    calibrated = set()

    if not os.path.isfile(path):
        print("未找到 HSV 标定文件：", path)
        return centers, tolerances, calibrated

    try:
        with open(path, "r", encoding="utf-8") as f:
            data = json.load(f)
        if not isinstance(data, dict) or data.get("version") != 2 or data.get("color_space") != "HSV":
            raise ValueError("不支持的标定文件版本")
        saved_centers = data["hsv_center"]
        saved_tols = data["hsv_tol"]
        if not isinstance(saved_centers, dict) or not isinstance(saved_tols, dict):
            raise ValueError("HSV 参数必须是颜色字典")
        saved_calibrated = data.get("calibrated_colors", [])
        if not isinstance(saved_calibrated, list):
            raise ValueError("calibrated_colors 格式错误")

        valid = set()
        for name in centers:
            c = _valid_triplet(saved_centers.get(name))
            t = _valid_triplet(saved_tols.get(name), positive=True)
            if c is not None and t is not None:
                # 防止损坏的标定文件生成非法 HSV 范围。
                if (0 <= c[0] < 180 and 0 <= c[1] <= 255 and 0 <= c[2] <= 255
                        and bool(np.all(t <= [90, 255, 255]))):
                    centers[name] = c
                    tolerances[name] = t
                    valid.add(name)

        calibrated = set(saved_calibrated) & valid
        print("已读取 HSV 标定文件：", path)
        print("已完成标定的颜色：", sorted(calibrated))
    except (OSError, ValueError, TypeError, KeyError) as exc:
        print("读取 HSV 标定文件失败，使用原始预设值：", exc)
        centers = {k: np.array(v, dtype=np.float32)
                   for k, v in DEFAULT_HSV_CENTER.items()}
        tolerances = {k: np.array(v, dtype=np.float32)
                      for k, v in DEFAULT_HSV_TOL.items()}
        calibrated.clear()
    return centers, tolerances, calibrated


def save_hsv_thresholds(centers, tolerances, calibrated, path=DEFAULT_CONFIG_PATH):
    """原子写入 JSON，避免程序中止导致旧标定文件被写坏。"""
    payload = {
        "version": 2,
        "color_space": "HSV",
        "hsv_center": {k: [float(x) for x in v] for k, v in centers.items()},
        "hsv_tol": {k: [float(x) for x in v] for k, v in tolerances.items()},
        "calibrated_colors": sorted(calibrated),
    }
    temp_path = path + ".tmp"
    try:
        with open(temp_path, "w", encoding="utf-8") as f:
            json.dump(payload, f, indent=2, ensure_ascii=False)
            f.flush()
            os.fsync(f.fileno())
        os.replace(temp_path, path)
        print("标定结果已保存：", path)
        return True
    except OSError as exc:
        print("保存 HSV 标定结果失败：", exc)
        try:
            if os.path.exists(temp_path):
                os.remove(temp_path)
        except OSError:
            pass
        return False


class ColorThresholds:
    """触屏标定、所有物料任务共用的一份HSV参数。"""
    def __init__(self, path=DEFAULT_CONFIG_PATH):
        self.path = path
        self.centers, self.tolerances, self.calibrated = load_hsv_thresholds(path)


def single_material(detector, bgr, point):
    colors = tuple(c for c, name in COLORS.items() if name in detector.hsv_source.calibrated)
    objects = detector.materials(bgr, "TABLE", colors)
    # 只选一个物块，优先选择离校准目标最近的；不要求同时出现三色。
    return min(objects, key=lambda obj: np.linalg.norm(np.asarray(obj["center"])-point)) if objects else None


def calibrate_table_colors(cam, dis, ts, table, colors, poll=None):
    """Touch HSV workflow, available only while no task is active."""
    from maix import app, image, time
    HSV_CENTER, HSV_TOL, CALIBRATED_COLORS = table.centers, table.tolerances, table.calibrated
    DOUBLE_CLICK_MS, TOL_STEP, SAMPLE_HALF, SAMPLE_BOX_HALF = 500, 1, 6, 10
    SKIP_RECT = (390, 5, 510, 55)
    H_PLUS_RECT, H_MINUS_RECT = (10, 50, 246, 105), (266, 50, 502, 105)
    S_PLUS_RECT, S_MINUS_RECT = (10, 115, 246, 170), (266, 115, 502, 170)
    V_PLUS_RECT, V_MINUS_RECT = (10, 180, 246, 235), (266, 180, 502, 235)
    NEXT_RECT = (150, 250, 362, 315)

    def read_touch():
        x, y, pressed = ts.read()
        if not pressed:
            return 0, 0, False
        x, y = image.resize_map_pos_reverse(
            WIDTH, HEIGHT, dis.width(), dis.height(),
            image.Fit.FIT_CONTAIN, x, y
        )
        return int(x), int(y), True

    def point_in_rect(x, y, rect):
        x1, y1, x2, y2 = rect
        return x1 <= x <= x2 and y1 <= y <= y2

    def wait_release():
        while not app.need_exit():
            if poll:
                poll()
            _, _, pressed = read_touch()
            if not pressed:
                return

    def draw_button(img, rect, text, color=(0, 255, 0)):
        x1, y1, x2, y2 = rect
        cv2.rectangle(img, (x1, y1), (x2, y2), color, 2)
        text_size = cv2.getTextSize(
            text, cv2.FONT_HERSHEY_SIMPLEX, 0.65, 2
        )[0]
        tx = x1 + (x2 - x1 - text_size[0]) // 2
        ty = y1 + (y2 - y1 + text_size[1]) // 2
        cv2.putText(img, text, (tx, ty),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65, color, 2)

    def show(cv_img):
        dis.show(image.cv2image(cv_img, bgr=True, copy=True))

    def make_mask(bgr_image, color):
        blur = cv2.GaussianBlur(bgr_image, (5, 5), 0)
        hsv = cv2.cvtColor(blur, cv2.COLOR_BGR2HSV)
        mask = hsv_mask(hsv, HSV_CENTER[color], HSV_TOL[color])
        mask = cv2.erode(mask, KERNEL, iterations=2)
        return cv2.dilate(mask, KERNEL, iterations=2)

    def sample_hsv_center(color):
        """双击进入确认模式，在画面中心对颜色取样；SKIP 不覆盖旧值。"""
        last_click_time = 0
        click_count = 0
        pressed_last = False
        sample_ready = False

        while not app.need_exit():
            if poll:
                poll()
            img = cam.read()
            raw_cv_img = image.image2cv(img, ensure_bgr=True, copy=True)
            cv_img = raw_cv_img.copy()
            h, w = cv_img.shape[:2]
            cx, cy = w // 2, h // 2

            cv2.rectangle(cv_img, (0, 0), (300, 40), (0, 0, 0), -1)
            cv2.putText(cv_img, "COLOR: " + color, (10, 28),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 255), 2)
            draw_button(cv_img, SKIP_RECT, "SKIP", (0, 0, 255))
            cv2.drawMarker(cv_img, (cx, cy), (0, 0, 255),
                           cv2.MARKER_CROSS, 14, 2)
            cv2.circle(cv_img, (cx, cy), 2, (0, 0, 255), -1)

            if not sample_ready:
                cv2.putText(cv_img, "DOUBLE CLICK", (170, 300),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0), 2)
            else:
                cv2.rectangle(cv_img,
                              (cx - SAMPLE_BOX_HALF, cy - SAMPLE_BOX_HALF),
                              (cx + SAMPLE_BOX_HALF, cy + SAMPLE_BOX_HALF),
                              (0, 255, 0), 2)
                cv2.putText(cv_img, "PRESS TO CONFIRM", (145, 300),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

            show(cv_img)
            x, y, pressed = read_touch()
            if pressed and not pressed_last:
                if point_in_rect(x, y, SKIP_RECT):
                    print("跳过颜色：", color)
                    wait_release()
                    return False
                now = time.ticks_ms()
                if not sample_ready:
                    if now - last_click_time <= DOUBLE_CLICK_MS:
                        click_count += 1
                    else:
                        click_count = 1
                    last_click_time = now
                    if click_count >= 2:
                        sample_ready = True
                        click_count = 0
                else:
                    roi = raw_cv_img[
                        cy - SAMPLE_HALF: cy + SAMPLE_HALF,
                        cx - SAMPLE_HALF: cx + SAMPLE_HALF
                    ]
                    HSV_CENTER[color] = sample_hsv(roi)
                    print(color, "HSV_CENTER =", HSV_CENTER[color])
                    wait_release()
                    return True
            pressed_last = pressed
        return False

    def draw_adjust_ui(show_img, color):
        draw_button(show_img, H_PLUS_RECT, "H+")
        draw_button(show_img, H_MINUS_RECT, "H-")
        draw_button(show_img, S_PLUS_RECT, "S+")
        draw_button(show_img, S_MINUS_RECT, "S-")
        draw_button(show_img, V_PLUS_RECT, "V+")
        draw_button(show_img, V_MINUS_RECT, "V-")
        draw_button(show_img, NEXT_RECT, "NEXT", (0, 255, 255))
        text = "H:{} S:{} V:{}".format(*[int(x) for x in HSV_TOL[color]])
        cv2.putText(show_img, text, (20, 45),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)

    def adjust_hsv_tol(color):
        """显示二值图，用原 H±、S±、V± 微调阈值；NEXT 时提交。"""
        pressed_last = False
        while not app.need_exit():
            if poll:
                poll()
            img = cam.read()
            cv_img = image.image2cv(img, ensure_bgr=True, copy=True)
            mask = make_mask(cv_img, color)
            show_img = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
            draw_adjust_ui(show_img, color)
            show(show_img)

            x, y, pressed = read_touch()
            if pressed and not pressed_last:
                if point_in_rect(x, y, NEXT_RECT):
                    print(color, "最终 HSV_CENTER =", HSV_CENTER[color])
                    print(color, "最终 HSV_TOL =", HSV_TOL[color])
                    wait_release()
                    return True
                elif point_in_rect(x, y, H_PLUS_RECT):
                    HSV_TOL[color][0] += TOL_STEP
                elif point_in_rect(x, y, H_MINUS_RECT):
                    HSV_TOL[color][0] -= TOL_STEP
                elif point_in_rect(x, y, S_PLUS_RECT):
                    HSV_TOL[color][1] += TOL_STEP
                elif point_in_rect(x, y, S_MINUS_RECT):
                    HSV_TOL[color][1] -= TOL_STEP
                elif point_in_rect(x, y, V_PLUS_RECT):
                    HSV_TOL[color][2] += TOL_STEP
                elif point_in_rect(x, y, V_MINUS_RECT):
                    HSV_TOL[color][2] -= TOL_STEP

                HSV_TOL[color][:] = np.clip(HSV_TOL[color], 1, [90, 255, 255])
                print(color, "HSV_TOL =", HSV_TOL[color])
            pressed_last = pressed
        return False

    def calibrate_colors(colors):
        """一次标定流程，NEXT 时把结果保存到磁盘；未完成的颜色不标记。"""
        print("进入 HSV 颜色标定：", list(colors))
        for color in colors:
            if app.need_exit():
                break
            print("------ 当前颜色：", color, "------")
            # 备份这一个颜色，避免在标定中断时把内存值留成半成品。
            old_center = HSV_CENTER[color].copy()
            old_tol = HSV_TOL[color].copy()
            old_was_calibrated = color in CALIBRATED_COLORS
            if not sample_hsv_center(color):
                continue
            if not adjust_hsv_tol(color):
                HSV_CENTER[color] = old_center
                HSV_TOL[color] = old_tol
                break

            # 对每个颜色分别保存：意外掉电也不必重新标定已完成的颜色。
            CALIBRATED_COLORS.add(color)
            if not save_hsv_thresholds(
                    HSV_CENTER, HSV_TOL, CALIBRATED_COLORS, table.path):
                # 保存失败就恢复此颜色之前的状态，避免误认为下次能复用。
                HSV_CENTER[color] = old_center
                HSV_TOL[color] = old_tol
                if not old_was_calibrated:
                    CALIBRATED_COLORS.discard(color)
                print("该颜色标定未保存，请检查设备磁盘权限：", color)
        print("标定过程结束，已完成：", sorted(CALIBRATED_COLORS))

    calibrate_colors(colors)


class Engine:
    """每个请求独立积累稳定帧；重复请求不重置，匹配ACK后停止识别。"""
    def __init__(self, cfg):
        self.cfg = cfg
        self.table = ColorThresholds()
        self.detector = Detector(cfg, self.table)
        self.request = None
        self.stopped = self.responded = False
        self.stable = Stable()
        self.state = "IDLE / HOLD 1.5s FOR HSV"
        self.clear_marks()

    def clear_marks(self):
        self.objects = []
        self.ring_points = self.center = self.inferred_slot = self.raw_color = None

    def active(self):
        return self.request is not None and self.request[1] != "IDLE" and not self.stopped

    def select(self, request):
        if request[1] == "ACK":
            if self.request is not None and request[0] == self.request[0] and self.responded:
                self.stopped = True
                self.state = "ACK RECEIVED / DETECTION OFF"
            return
        if request == self.request:
            return
        self.request = request
        self.stopped = self.responded = False
        self.stable.reset()
        self.clear_marks()
        self.state = "IDLE / HOLD 1.5s FOR HSV" if request[1] == "IDLE" else request[1] + " / WAIT FRAME"

    def process(self, bgr, qr_codes=()):
        if not self.active():
            return None
        self.objects = []
        self.ring_points = self.center = self.inferred_slot = None
        req, task, target = self.request[:3]
        parallel = task == "PARALLEL"
        mode = ("RING" if target == 2 else "OCCUPIED") if parallel else task
        result = None
        if mode == "QR":
            codes = {c.strip() for c in qr_codes if valid_code(c.strip())}
            result = self.stable.update(codes.pop() if len(codes) == 1 else None)
            self.state = "QR / STABLE" if result else "QR / WAIT CODE"
        elif mode == "TABLE":
            point = self.request[3:] if len(self.request) == 5 else RAW_PICK_POINT
            obj = single_material(self.detector, bgr, point)
            self.objects = [obj] if obj is not None else []
            color = obj["color"] if obj is not None else None
            if color != self.raw_color:
                self.stable.reset()
                self.raw_color = color
            self.center = obj["center"] if obj is not None else None
            result = self.stable.update(self.center)
            self.state = "TABLE / " + COLORS[color] if color else "TABLE / NO BLOCK OR NEED HSV"
            if result is not None:
                result = np.rint(result)  # 与v2一致，亚像素噪声不触发固定粗调。
                self.center = result
        elif mode == "RING":
            points = self.detector.rings(bgr)
            centers = self.detector.ring_centers
            self.ring_points = points if points is not None else np.asarray(centers)
            result = points if parallel else self.stable.update(points)
            self.state = "RING / %d TARGETS" % len(centers)
            if points is not None:
                self.center = points[target-1]
        else:  # OCCUPIED：下层左中右颜色已由App明确指定。
            colors = triple(target)
            available = tuple(c for c in colors if COLORS[c] in self.table.calibrated)
            points = None
            if len(available) >= 2:
                self.objects = self.detector.materials(bgr, "OCCUPIED", available)
                points, self.inferred_slot = occupied_points(self.objects, colors)
            self.ring_points = points
            self.center = points[1] if points is not None else None
            result = points if parallel else self.stable.update(points)
            self.state = "OCCUPIED / WAIT 2 DISTINCT COLORS" if points is None else "OCCUPIED / 3 POSITIONS"
            if len(available) < 2:
                self.state = "OCCUPIED / NEED HSV FOR AT LEAST 2 COLORS"
            if self.inferred_slot is not None:
                self.state += " / EST " + COLORS[colors[self.inferred_slot]]
        self.responded = True  # STM32粗调可确认NONE；任何已发送回复的匹配ACK都停止任务。
        if result is None:
            return "VISION,%d,NONE\n" % req
        if mode == "QR":
            return "VISION,%d,QR,%s\n" % (req, result)
        if parallel:
            return "VISION,%d,PARALLEL,%d,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f\n" % (req, target, *np.asarray(result).reshape(-1))
        if mode == "RING":
            result = result[target-1]
        elif mode == "OCCUPIED":
            result = result[1]
        self.center = result
        return "VISION,%d,%s,%d,%.1f,%.1f\n" % (req, mode, target, *result)


def parallel_info(points):
    """只显示v2使用的三点拟合倾角；电机修正仍由STM32完成。"""
    if points is None or np.asarray(points).shape != (3, 2):
        return None
    points = np.asarray(points, dtype=float)
    x, y = points[:, 0], points[:, 1]
    x, y = x-x.mean(), y-y.mean()
    if np.dot(x, x) <= 1e-9:
        return None
    slope = np.dot(x, y)/np.dot(x, x)
    return math.degrees(math.atan(slope)), float(np.ptp(points[:, 1]))


def draw_status(bgr, engine, receiver, rx_bytes, last_tx, elapsed_ms, uptime):
    """先完成检测再绘制；识别坐标始终是原始512×320。所有状态放在图像外。"""
    show = cv2.copyMakeBorder(bgr, 0, FOOTER_HEIGHT, 0, 0, cv2.BORDER_CONSTANT, value=(0, 0, 0))
    def text(label, x, y, color=(0, 255, 255), scale=.38):
        size = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, scale, 1)[0][0]
        cv2.putText(show, label, (max(0, min(x, WIDTH-size-1)), y), cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1)
    target = engine.request[3:] if engine.request and engine.request[1] == "TABLE" and len(engine.request) == 5 else RAW_PICK_POINT
    cv2.drawMarker(show, tuple(round(v) for v in target), (255, 255, 255), cv2.MARKER_CROSS, 20, 1)
    coordinate, point_text, angle_text = "P:-- dX:-- dY:--", "L/M/R:--", "ANGLE:--"
    if engine.active():
        mode = engine.request[1]
        roi_mode = "RING" if mode == "PARALLEL" and engine.request[2] == 2 else "OCCUPIED" if mode == "PARALLEL" else mode
        if roi_mode in engine.cfg["rois"]:
            x0, y0, x1, y1 = engine.cfg["rois"][roi_mode]
            cv2.rectangle(show, (x0, y0), (x1-1, y1-1), (0, 120, 0), 1)
        for obj in engine.objects:
            x, y = (round(v) for v in obj["center"])
            cv2.drawMarker(show, (x, y), (0, 255, 0), cv2.MARKER_CROSS, 12, 1)
            text("%d:%s (%.1f,%.1f)" % (obj["color"], COLORS[obj["color"]], *obj["center"]),
                 x+6, max(12, min(HEIGHT-2, y-8)), (0, 255, 0))
        if engine.ring_points is not None and len(engine.ring_points):
            labels = ("L", "M", "R") if len(engine.ring_points) == 3 else tuple("C%d" % (i+1) for i in range(len(engine.ring_points)))
            lines = []
            for i, (name, p) in enumerate(zip(labels, engine.ring_points)):
                name = ("EST-" if i == engine.inferred_slot else "") + name
                label = "%s(%.1f,%.1f)" % (name, *p)
                lines.append(label)
                cv2.drawMarker(show, tuple(round(v) for v in p), (0, 180, 255), cv2.MARKER_CROSS, 14, 1)
                text(label, round(p[0])+6, max(14, min(HEIGHT-2, round(p[1])-10)))
            point_text = " ".join(lines)
        if engine.center is not None:
            x, y = engine.center
            coordinate = "P:(%.1f,%.1f) dX:%+.1f dY:%+.1f" % (x, y, x-target[0], y-target[1])
        info = parallel_info(engine.ring_points)
        if info is not None:
            angle_text = "ANGLE:%+.3fdeg spreadY:%.1fpx" % info
    ids = "/".join(str(i) for i, name in COLORS.items() if name in engine.table.calibrated) or "NONE"
    stability = " snapshot" if engine.request and engine.request[1] == "PARALLEL" else " stable:%d/3" % len(engine.stable.samples)
    lines = ["V1 DEBUG %s %.0fms UP:%ds" % ("ON" if engine.active() else "OFF", elapsed_ms, uptime),
             engine.state, "RX " + (receiver.last_command or repr(receiver.last_data)),
             "TX " + (last_tx.strip() or "NONE"), coordinate, point_text,
             angle_text + stability,
             "U2 RX:%d OK:%d BAD:%d HSV:%s" % (rx_bytes, receiver.accepted, receiver.rejected, ids)]
    for i, line in enumerate(lines):
        text(line[:78], 5, HEIGHT+17+i*19, (0, 255, 0) if i == 0 else (0, 255, 255))
    return show



def open_camera_uart():
    """Set BOTH UART pin functions before opening the selected port (official API).

    No port scanning or automatic switch to ttyS4: pins must match actual wiring.
    """
    from maix import uart, pinmap, sys, err
    board = sys.device_id()
    mapping = ({"/dev/ttyS2": {"B0": "UART2_TX", "B1": "UART2_RX"},
                "/dev/ttyS4": {"A21": "UART4_TX", "A22": "UART4_RX"}}
               if board == "maixcam2" else
               {"/dev/ttyS0": {"A16": "UART0_TX", "A17": "UART0_RX"},
                "/dev/ttyS1": {"A19": "UART1_TX", "A18": "UART1_RX"}})
    pins = CAMERA_UART_PINS if CAMERA_UART_PINS is not None else mapping.get(CAMERA_UART_DEVICE)
    if pins is None:
        raise RuntimeError("No verified UART pin mapping for %s %s; set CAMERA_UART_DEVICE/PINS to actual wiring" % (board, CAMERA_UART_DEVICE))
    number = CAMERA_UART_DEVICE.rsplit("ttyS", 1)[-1]
    if len(pins) != 2 or set(pins.values()) != {"UART%s_TX" % number, "UART%s_RX" % number}:
        raise ValueError("CAMERA_UART_PINS must contain matching TX and RX functions")
    for pin, function in pins.items():
        err.check_raise(pinmap.set_pin_function(pin, function), "Failed UART pin %s -> %s" % (pin, function))
    print("CAM UART:", board, CAMERA_UART_DEVICE, pins, "115200 8N1")
    return uart.UART(CAMERA_UART_DEVICE, 115200)


class TaskLight:
    """External PW5 (B3) high during tasks/calibration; IDLE/exit drives it low."""
    def __init__(self):
        from maix import gpio, pinmap, err
        err.check_raise(pinmap.set_pin_function(TASK_LIGHT_PIN, TASK_LIGHT_GPIO), "Failed task light pin")
        self.gpio = gpio.GPIO(TASK_LIGHT_GPIO, gpio.Mode.OUT)
        self.active = False
        self.gpio.value(0)

    def set_active(self, active):
        active = bool(active)
        if active != self.active:
            self.gpio.value(1 if active else 0)
            self.active = active

    def update(self, request):
        self.set_active(request is not None and request[1] != "IDLE")

    def close(self):
        self.gpio.value(0)
        self.active = False


class UsbQrCamera:
    """Original QR-only camera settings; never substitute the material camera."""
    def __init__(self):
        self.cap = None
        self.request = None
        self.state = "USB QR IDLE"
        self.retry_at = 0.

    def close(self):
        if self.cap is not None:
            self.cap.release()
            self.cap = None

    def select(self, request):
        if request == self.request:
            if request is None or request[1] != "QR" or self.cap is not None or time.monotonic() < self.retry_at:
                return
        self.close()
        self.request = request
        self.state = "USB QR IDLE"
        if request is None or request[1] != "QR":
            return
        self.retry_at = time.monotonic() + 1.
        try:
            self.cap = cv2.VideoCapture(QR_CAMERA_DEVICE)
            self.cap.set(cv2.CAP_PROP_FPS, 30)
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            if not self.cap.isOpened():
                self.close()
                self.state = "USB QR CAMERA OPEN FAILED"
            else:
                self.state = "USB QR READY"
        except cv2.error:
            self.close()
            self.state = "USB QR CAMERA OPEN FAILED"

    def read(self):
        if self.cap is None:
            return None
        try:
            ok, frame = self.cap.read()
        except cv2.error:
            ok, frame = False, None
        if not ok or frame is None or frame.ndim != 3 or frame.shape[2] != 3:
            self.close()
            self.retry_at = time.monotonic() + 1.
            self.state = "USB QR FRAME READ FAILED"
            return None
        self.state = "USB QR READY"
        return frame


def save_error_log(stage, request, path=ERROR_LOG_PATH):
    """在异常处理内调用；保留最后一次异常，供安装应用退出后查看。"""
    report = "%s\nBUILD: %s\nSTAGE: %s\nREQUEST: %r\n%s" % (
        time.strftime("%Y-%m-%d %H:%M:%S"), VISION_BUILD, stage, request,
        traceback.format_exc())
    print("VISION ERROR\n" + report, flush=True)
    try:
        with open(path, "w", encoding="utf-8") as handle:
            handle.write(report)
            handle.flush()
            os.fsync(handle.fileno())
    except OSError as exc:
        print("Cannot save vision error log:", exc, flush=True)


def read_material_frame(cam):
    from maix import image
    frame = cam.read()
    if frame is None:
        raise ValueError("Material camera returned no frame")
    bgr = image.image2cv(frame, ensure_bgr=True, copy=True)
    if not isinstance(bgr, np.ndarray) or bgr.shape != (HEIGHT, WIDTH, 3) or bgr.dtype != np.uint8:
        raise ValueError("Invalid material camera image")
    return bgr


def main():
    """仅负责收包、单任务检测、回包、调试显示；不调度比赛流程。"""
    cam = disp = serial = light = qr_camera = None
    engine = None
    stage = "Import Maix"
    try:
        from maix import camera, display, app, image
        print("VISION DEBUG:", VISION_BUILD, "ENTRY:", os.path.abspath(__file__), flush=True)
        stage = "Load HSV / ROI"
        cfg, _ = load_config()
        engine, receiver = Engine(cfg), LineReceiver()
        stage = "Open UART2"
        serial = open_camera_uart()
        stage = "Open camera / display"
        cam, disp = camera.Camera(WIDTH, HEIGHT), display.Display()
        qr_camera = UsbQrCamera()
        stage = "Init B3 task light"
        light = TaskLight()
        try:
            from maix import touchscreen
            touch = touchscreen.TouchScreen()
        except Exception as exc:
            print("Touch calibration unavailable:", exc, flush=True)
            touch = None
        rx_bytes = 0
        last_tx = last_state = ""
        last_process = elapsed_ms = last_tx_log = 0.
        press_start = None
        capture_fault = False
        started = time.monotonic()

        def receive_commands():
            nonlocal rx_bytes, last_process
            data = serial.read()
            rx_bytes += len(data or b"")
            changed = False
            for request in receiver.feed(data):
                old_request, old_stopped = engine.request, engine.stopped
                engine.select(request)
                changed |= old_request != engine.request
                if old_request != engine.request or old_stopped != engine.stopped:
                    print("RX:", request, flush=True)
                    last_process = 0.
            return changed

        def poll_calibration():
            receive_commands()
            if engine.active():
                raise InterruptedError("STM32 task received")

        print("READY / waiting CAM / UART2 B0 TX, B1 RX / 115200", flush=True)
        while not app.need_exit():
            stage = "UART receive"
            changed = receive_commands()
            active = engine.request if engine.active() else None
            qr_mode = active is not None and active[1] == "QR"
            if changed:
                # 先显示收到了什么指令，再做可能耗时的USB打开或取帧。
                waiting = np.zeros((HEIGHT, WIDTH, 3), np.uint8)
                show = draw_status(waiting, engine, receiver, rx_bytes, last_tx, 0., time.monotonic()-started)
                disp.show(image.cv2image(show, bgr=True, copy=True))
            stage = "Task light / USB select"
            light.update(active)
            qr_camera.select(active)
            stage = "USB capture" if qr_mode else "Material capture"
            qr_frame = qr_camera.read() if qr_mode else None
            capture_ok = True
            if qr_mode:
                img = cv2.resize(qr_frame, (WIDTH, HEIGHT)) if qr_frame is not None else np.zeros((HEIGHT, WIDTH, 3), np.uint8)
            else:
                try:
                    img = read_material_frame(cam)
                    if capture_fault:
                        print("Material camera recovered", flush=True)
                    capture_fault = False
                except MemoryError:
                    raise
                except Exception as exc:
                    if not capture_fault:
                        print("Material frame retry:", repr(exc), flush=True)
                    capture_fault, capture_ok = True, False
                    engine.clear_marks()
                    engine.stable.reset()
                    img = np.zeros((HEIGHT, WIDTH, 3), np.uint8)
            now = time.monotonic()
            if not capture_ok:
                engine.state = "MATERIAL FRAME FAILED / NO RESULT SENT"
            elif engine.active() and now-last_process >= PROCESS_INTERVAL:
                stage = "Process " + engine.request[1]
                start, codes = time.monotonic(), []
                if qr_frame is not None:
                    codes = [q.payload().strip() for q in image.cv2image(qr_frame, bgr=True, copy=False).find_qrcodes()]
                if qr_mode and qr_frame is None:
                    engine.state = qr_camera.state
                    response = None  # 无图像不是NONE，不让STM32拿故障帧做判断。
                else:
                    response = engine.process(img, codes)
                if response:
                    stage = "UART transmit"
                    serial.write(response.encode("ascii"))
                    last_tx = response
                    if now-last_tx_log >= .5:
                        print("TX:", response.strip(), flush=True)
                        last_tx_log = now
                elapsed_ms = (time.monotonic()-start)*1000
                last_process = time.monotonic()
            if engine.state != last_state:
                print("STATE:", engine.state, flush=True)
                last_state = engine.state
            if not engine.active():
                elapsed_ms = 0.
                if capture_ok:
                    engine.state = "ACK RECEIVED / DETECTION OFF" if engine.stopped else "IDLE / HOLD 1.5s FOR HSV"
            if touch is not None and not engine.active() and capture_ok:
                stage = "Touch HSV calibration"
                _, _, pressed = touch.read()
                if not pressed:
                    press_start = None
                elif press_start is None:
                    press_start = now
                elif now-press_start >= 1.5:
                    light.set_active(True)
                    try:
                        calibrate_table_colors(cam, disp, touch, engine.table,
                            tuple(COLORS.values()), poll_calibration)
                    except InterruptedError:
                        pass
                    finally:
                        engine.table.centers, engine.table.tolerances, engine.table.calibrated = load_hsv_thresholds(engine.table.path)
                        engine.stable.reset()
                        light.update(engine.request if engine.active() else None)
                    last_process, press_start = 0., None
            else:
                press_start = None
            stage = "Display"
            show = draw_status(img, engine, receiver, rx_bytes, last_tx, elapsed_ms, time.monotonic()-started)
            disp.show(image.cv2image(show, bgr=True, copy=True))
            time.sleep(.01 if capture_ok else PROCESS_INTERVAL)
    except Exception as exc:
        save_error_log(stage, engine.request if engine else None)
        if disp is not None:
            error = np.zeros((HEIGHT, WIDTH, 3), np.uint8)
            cv2.putText(error, "V1 DEBUG ERROR / " + stage[:45], (5, 30), cv2.FONT_HERSHEY_SIMPLEX, .4, (0, 0, 255), 1)
            cv2.putText(error, str(exc)[:70], (5, 65), cv2.FONT_HERSHEY_SIMPLEX, .35, (0, 255, 255), 1)
            disp.show(image.cv2image(error, bgr=True, copy=True))
        raise
    finally:
        for device in (light, qr_camera, serial, cam):
            close = getattr(device, "close", None)
            if close:
                try:
                    close()
                except Exception as exc:
                    print("Cleanup:", repr(exc), flush=True)


if __name__ == "__main__":
    main()

