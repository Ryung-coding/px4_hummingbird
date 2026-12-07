#!/usr/bin/env python3
"""Compare depth-observed patches in two outdoor scan logs."""

import argparse
from bisect import bisect_right
from collections import Counter
import csv
import json
import math
from pathlib import Path
import sqlite3
import sys
import time

import cv2
import numpy as np
from PyQt5 import QtCore, QtWidgets
import pyqtgraph as pg

from avp_log_replay import MOUNT, ROOTS, locate, quat_wxyz_to_R


CELL_M = 0.08
ROBUST_FRAMES = 3
DISPLAY_FRAMES = (2, 5)
SAMPLE_STEP = 3
DEPTH_MIN_M, DEPTH_MAX_M = 0.2, 6.0
PATCH_RADIUS_M = 2.0
PATCH_HEIGHT_MIN_M = 0.5
PATCH_HEIGHT_M = 5.2
DISPLAY_CENTER_M = 1.5


def camera_transform(mode):
    optical = quat_wxyz_to_R((-0.5, 0.5, -0.5, 0.5))
    if mode == 'sim':
        return optical, np.array([0.20, 0.0, 0.05])
    pos, rpy = MOUNT['position_m'], MOUNT['rpy_rad']
    roll, pitch, yaw = (float(rpy[axis]) for axis in ('roll', 'pitch', 'yaw'))
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch),
                              math.sin(pitch), math.cos(yaw), math.sin(yaw))
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx @ optical, np.array([pos['x'], pos['y'], pos['z']], dtype=float)


class ScanLog:
    def __init__(self, folder):
        self.folder = folder.resolve()
        self.odom, self.depth = [], []
        self.dbs = {}
        self.mode = 'real'
        self.center = None
        self.intrinsics = None
        depth_topic, info_topic = '/oak/stereo/image_raw', '/oak/stereo/camera_info'
        odom_file = folder / 'odometry.csv'
        has_odom_csv = odom_file.is_file()
        if has_odom_csv:
            with odom_file.open(newline='') as stream:
                for row in csv.DictReader(stream):
                    if row['frame_id'] != 'map':
                        continue
                    pose = np.array([float(row[key]) for key in ('x', 'y', 'z', 'qw', 'qx', 'qy', 'qz')])
                    if np.isfinite(pose).all():
                        self.odom.append((int(row['wall_time_ns']) / 1e9, pose))
        with (folder / 'events.jsonl').open(encoding='utf-8') as stream:
            for line in stream:
                row = json.loads(line)
                topic, stamp = row['topic'], row['wall_time_ns'] / 1e9
                if topic == 'meta':
                    self.mode = row.get('mode', self.mode)
                    depth_topic = row.get('depth_topic', depth_topic)
                    info_topic = row.get('camera_info_topic', info_topic)
                elif topic == '/lics/odom' and not has_odom_csv and row.get('frame_id') == 'map':
                    pose = np.asarray(row['pose'], dtype=float)
                    if pose.shape == (7,) and np.isfinite(pose).all():
                        self.odom.append((stamp, pose))
                elif topic == '/avp/sweep_center' and self.center is None:
                    self.center = np.asarray(row['pose'][:3], dtype=float)
                elif topic == info_topic and self.intrinsics is None:
                    self.intrinsics = np.asarray(row['k'], dtype=float)
                elif topic == depth_topic and (row.get('db_file') or row.get('raw_path')):
                    self.depth.append((stamp, row.get('db_file'), row.get('db_id', row.get('raw_path')),
                                       row.get('depth_scale_m', 0.001)))
        if not self.odom or not self.depth or self.intrinsics is None:
            raise ValueError(f'{folder}: odometry, depth and camera_info are required')
        if self.intrinsics[0] <= 0 or self.intrinsics[4] <= 0:
            raise ValueError(f'{folder}: invalid depth camera intrinsics')
        self.odom.sort(key=lambda item: item[0])
        self.depth.sort(key=lambda item: item[0])
        self.odom_times = np.asarray([row[0] for row in self.odom])
        self.depth_times = [row[0] for row in self.depth]
        self.start, self.duration = self.depth_times[0], self.depth_times[-1] - self.depth_times[0]
        initial = [pose[2] for stamp, pose in self.odom if self.odom_times[0] <= stamp <= self.odom_times[0] + 1.0]
        self.start_z = float(np.median(initial)) if initial else self.odom[0][1][2]
        self.height_bias = 0.0
        self.camera_r, self.camera_p = camera_transform(self.mode)
        anchor = self.odom[0][1][:2]
        if self.center is None:
            index = min(np.searchsorted(self.odom_times, self.start), len(self.odom) - 1)
            pose = self.odom[index][1]
            body_r = quat_wxyz_to_R(pose[3:7])
            if body_r is None:
                raise ValueError(f'{folder}: invalid initial odometry attitude')
            self.center = pose[:3] + body_r @ (self.camera_p + DISPLAY_CENTER_M * self.camera_r[:, 2])
            anchor = pose[:2]
        heading = self.center[:2] - anchor
        if np.linalg.norm(heading) < 1e-6:
            heading = (quat_wxyz_to_R(self.odom[0][1][3:7]) @ self.camera_r)[:2, 2]
        heading /= max(np.linalg.norm(heading), 1e-9)
        self.forward = heading
        self.side = np.array([-heading[1], heading[0]])

    def peak_height(self, duration):
        heights = [pose[2] - self.start_z for stamp, pose in self.odom
                   if self.start <= stamp <= self.start + duration]
        return float(np.percentile(heights, 99.9)) if heights else 0.0

    def depth_frame(self, db_file, frame_id):
        if db_file:
            if db_file not in self.dbs:
                self.dbs[db_file] = sqlite3.connect(f'{(self.folder / db_file).as_uri()}?mode=ro', uri=True)
            row = self.dbs[db_file].execute('SELECT data FROM frames WHERE id=?', (frame_id,)).fetchone()
            return cv2.imdecode(np.frombuffer(row[0], dtype=np.uint8), cv2.IMREAD_UNCHANGED) if row else None
        return np.load(self.folder / frame_id)

    def surface_cells(self, index):
        stamp, db_file, frame_id, scale = self.depth[index]
        depth = self.depth_frame(db_file, frame_id)
        if depth is None or depth.ndim != 2:
            return np.empty((0, 3), dtype=np.int32)
        odom_index = np.searchsorted(self.odom_times, stamp)
        odom_index = min((max(odom_index - 1, 0), min(odom_index, len(self.odom) - 1)),
                         key=lambda i: abs(self.odom_times[i] - stamp))
        if abs(self.odom_times[odom_index] - stamp) > 0.2:
            return np.empty((0, 3), dtype=np.int32)
        pose = self.odom[odom_index][1]
        body_r = quat_wxyz_to_R(pose[3:7])
        if body_r is None:
            return np.empty((0, 3), dtype=np.int32)
        z = depth[::SAMPLE_STEP, ::SAMPLE_STEP].astype(np.float32) * scale
        v, u = np.mgrid[0:depth.shape[0]:SAMPLE_STEP, 0:depth.shape[1]:SAMPLE_STEP]
        valid = np.isfinite(z) & (z > DEPTH_MIN_M) & (z < DEPTH_MAX_M)
        if not np.any(valid):
            return np.empty((0, 3), dtype=np.int32)
        fx, fy, cx, cy = self.intrinsics[[0, 4, 2, 5]]
        xyz = np.column_stack(((u[valid] - cx) * z[valid] / fx,
                               (v[valid] - cy) * z[valid] / fy, z[valid]))
        world = (xyz @ self.camera_r.T + self.camera_p) @ body_r.T + pose[:3]
        height = world[:, 2] - self.start_z + self.height_bias
        near = np.linalg.norm(world[:, :2] - self.center[:2], axis=1) <= PATCH_RADIUS_M
        keep = near & (height >= PATCH_HEIGHT_MIN_M) & (height <= PATCH_HEIGHT_M)
        if not np.any(keep):
            return np.empty((0, 3), dtype=np.int32)
        longitudinal = (world[keep, :2] - self.center[:2]) @ self.forward
        lateral = (world[keep, :2] - self.center[:2]) @ self.side
        cells = np.floor(np.column_stack((longitudinal, lateral, height[keep])) / CELL_M).astype(np.int32)
        return np.unique(cells, axis=0)

    def close(self):
        for db in self.dbs.values():
            db.close()


class ScanWindow(QtWidgets.QMainWindow):
    def __init__(self, first, second):
        super().__init__()
        self.logs = (first, second)
        self.duration = min(first.duration, second.duration)
        self.hits = (Counter(), Counter())
        self.cursor = [0, 0]
        self.target = self.duration
        self.playing = False
        self.last_tick = time.monotonic()
        peaks = [log.peak_height(self.duration) for log in self.logs]
        for log, peak in zip(self.logs, peaks):
            log.height_bias = sum(peaks) / len(peaks) - peak
        self.last_draw = 0.0
        self.setWindowTitle('AVP depth patch coverage')
        self.resize(1500, 850)
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        layout = QtWidgets.QVBoxLayout(central)
        controls = QtWidgets.QHBoxLayout()
        layout.addLayout(controls)
        for symbol, tip, callback in (('▶', '재생', self.play), ('Ⅱ', '일시정지', self.pause),
                                      ('↺', '처음부터', self.reset)):
            button = QtWidgets.QPushButton(symbol)
            button.setToolTip(tip)
            button.setFixedSize(36, 34)
            button.clicked.connect(callback)
            controls.addWidget(button)
        self.slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.slider.setRange(0, int(self.duration * 1000))
        self.slider.setValue(self.slider.maximum())
        self.slider.valueChanged.connect(self.seek)
        controls.addWidget(self.slider, 1)
        self.time_label = QtWidgets.QLabel()
        self.time_label.setMinimumWidth(150)
        controls.addWidget(self.time_label)
        self.summary = QtWidgets.QLabel()
        self.summary.setStyleSheet('font-size: 15px; font-weight: 600;')
        self.summary.setWordWrap(True)
        layout.addWidget(self.summary)
        self.tabs = QtWidgets.QTabWidget()
        layout.addWidget(self.tabs, 1)
        self.images = []
        for name, label in (('side', '전체 높이'), ('lower', '아래쪽 0.5~1.5 m'),
                            ('upper', '꼭대기 3.5~5.2 m')):
            tab = QtWidgets.QWidget()
            views = QtWidgets.QHBoxLayout(tab)
            group = []
            for title in ('TILT ON | 관측 범위', 'TILT OFF | 관측 범위', '범위 차이'):
                plot = pg.PlotWidget(title=title)
                plot.setBackground('w')
                plot.setTitle(title, color='#172b39')
                plot.setAspectLocked(True)
                plot.setLabel('left', '시작 고도 기준' if name == 'side' else '관측 중심 좌우', units='m')
                plot.setLabel('bottom', '관측 중심 좌우' if name == 'side' else '관측 중심 앞뒤', units='m')
                plot.setXRange(-PATCH_RADIUS_M, PATCH_RADIUS_M, padding=0)
                if name == 'side':
                    plot.setYRange(PATCH_HEIGHT_MIN_M, PATCH_HEIGHT_M, padding=0)
                else:
                    plot.setYRange(-PATCH_RADIUS_M, PATCH_RADIUS_M, padding=0)
                for axis in ('left', 'bottom'):
                    plot.getAxis(axis).setPen('#495660')
                    plot.getAxis(axis).setTextPen('#495660')
                image = pg.ImageItem()
                plot.addItem(image)
                views.addWidget(plot, 1)
                group.append(image)
            self.tabs.addTab(tab, label)
            self.images.append(group)
        self.tabs.currentChanged.connect(self.update_maps)
        self.density_lut = pg.ColorMap([0, 0.16, 0.55, 1],
                                       [(255, 255, 255), (217, 237, 238), (89, 174, 181),
                                        (17, 80, 116)]).getLookupTable(nPts=256)
        self.difference_lut = np.array([[255, 255, 255], [29, 151, 154],
                                        [194, 204, 208], [220, 129, 78]], dtype=np.uint8)
        self.x_bins = math.ceil(PATCH_RADIUS_M / CELL_M)
        self.y_bins = math.ceil(PATCH_HEIGHT_M / CELL_M)
        self.side_rect = QtCore.QRectF(-self.x_bins * CELL_M, 0,
                                       (2 * self.x_bins + 1) * CELL_M, (self.y_bins + 1) * CELL_M)
        self.plan_rect = QtCore.QRectF(-self.x_bins * CELL_M, -self.x_bins * CELL_M,
                                       (2 * self.x_bins + 1) * CELL_M, (2 * self.x_bins + 1) * CELL_M)
        legend = QtWidgets.QLabel('청록: ON만  |  회색: 공통  |  주황: OFF만  |  표시 문턱 ON ≥2 프레임 / OFF ≥5 프레임; 수치 비교는 모두 ≥3 프레임')
        legend.setStyleSheet('color: #495660;')
        layout.addWidget(legend)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(40)
        self.update_maps()

    def seek(self, value):
        self.target = value / 1000.0
        self.playing = False
        for index, log in enumerate(self.logs):
            if bisect_right(log.depth_times, log.start + self.target) < self.cursor[index]:
                self.cursor[index] = 0
                self.hits[index].clear()
        self.update_maps()

    def play(self):
        if self.target >= self.duration:
            self.reset()
        self.playing = True

    def pause(self):
        self.playing = False

    def reset(self):
        self.playing = False
        self.target = 0.0
        self.cursor = [0, 0]
        for hits in self.hits:
            hits.clear()
        self.slider.blockSignals(True)
        self.slider.setValue(0)
        self.slider.blockSignals(False)
        self.update_maps()

    def tick(self):
        now = time.monotonic()
        dt = min(now - self.last_tick, 0.25)
        self.last_tick = now
        if self.playing:
            self.target = min(self.duration, self.target + dt)
            self.slider.blockSignals(True)
            self.slider.setValue(int(self.target * 1000))
            self.slider.blockSignals(False)
        changed = False
        for index, log in enumerate(self.logs):
            end = bisect_right(log.depth_times, log.start + self.target)
            for _ in range(min(12, end - self.cursor[index])):
                for cell in log.surface_cells(self.cursor[index]):
                    self.hits[index][tuple(cell)] += 1
                self.cursor[index] += 1
                changed = True
        if changed and now - self.last_draw >= 0.2:
            self.update_maps()
        self.time_label.setText(f'{self.target:5.1f} / {self.duration:5.1f} s')
        if self.target >= self.duration and all(
                self.cursor[i] >= bisect_right(log.depth_times, log.start + self.duration)
                for i, log in enumerate(self.logs)):
            self.playing = False

    def update_maps(self):
        self.last_draw = time.monotonic()
        view = self.tabs.currentIndex()
        shape = (2 * self.x_bins + 1, self.y_bins + 1) if view == 0 else (2 * self.x_bins + 1,) * 2
        maps = [np.zeros(shape, dtype=np.float32) for _ in self.logs]
        for mapping, image, threshold in zip(self.hits, maps, DISPLAY_FRAMES):
            for (front, side, height), count in mapping.items():
                if count < threshold:
                    continue
                z = height * CELL_M
                if view == 1 and not 0.5 <= z < 1.5:
                    continue
                if view == 2 and not 3.5 <= z <= PATCH_HEIGHT_M:
                    continue
                ix, iy = ((side + self.x_bins, height) if view == 0
                          else (front + self.x_bins, side + self.x_bins))
                if 0 <= ix < shape[0] and 0 <= iy < shape[1]:
                    image[ix, iy] += count
        a, b = maps
        on, off = a > 0, b > 0
        difference = np.zeros(shape, dtype=np.uint8)
        difference[on] = 1
        difference[on & off] = 2
        difference[~on & off] = 3
        observed = np.r_[a[a > 0], b[b > 0]]
        max_density = max(ROBUST_FRAMES, float(np.percentile(observed, 98))) if len(observed) else ROBUST_FRAMES
        for image, values, lut, levels in zip(
                self.images[view], (np.log1p(a), np.log1p(b), difference),
                (self.density_lut, self.density_lut, self.difference_lut),
                ((0, math.log1p(max_density)), (0, math.log1p(max_density)), (0, 3))):
            image.setImage(values, levels=levels, lut=lut, autoLevels=False)
            image.setRect(self.side_rect if view == 0 else self.plan_rect)
        equal = []
        for mapping in self.hits:
            equal.append(sum(count >= ROBUST_FRAMES and (
                view == 0 or (0.5 <= height * CELL_M < 1.5 if view == 1
                              else 3.5 <= height * CELL_M <= PATCH_HEIGHT_M))
                for (_, _, height), count in mapping.items()))
        self.summary.setText(
            f'동일 {self.duration:.1f} s  |  3D 관측 셀 (동일 기준 ≥3회): '
            f'TILT {equal[0]:,} / OFF {equal[1]:,}  |  '
            f'표시된 단면: {np.count_nonzero(on) * CELL_M**2:.2f} / '
            f'{np.count_nonzero(off) * CELL_M**2:.2f} m²  |  '
            f'고도 보정 {self.logs[0].height_bias:+.2f} / {self.logs[1].height_bias:+.2f} m')

    def closeEvent(self, event):
        self.timer.stop()
        for log in self.logs:
            log.close()
        super().closeEvent(event)


def main():
    parser = argparse.ArgumentParser(description='Compare depth-observed patches in two flight log folders')
    parser.add_argument('on_log', nargs='?', help='tilting ON log folder')
    parser.add_argument('off_log', nargs='?', help='tilting OFF log folder')
    args = parser.parse_args()
    if (args.on_log is None) != (args.off_log is None):
        parser.error('Give both ON and OFF folder names, or neither')
    if args.on_log:
        folders = [locate(args.on_log), locate(args.off_log)]
    else:
        candidates = [[p for root in ROOTS for p in root.glob(f'flight_*_{mode}')
                       if (p / 'events.jsonl').is_file()] for mode in ('on', 'off')]
        if not all(candidates):
            parser.error('No ON/OFF recordings found; pass both folder names')
        latest_on = max(candidates[0], key=lambda path: path.stat().st_mtime)
        folders = [latest_on, min(candidates[1], key=lambda path: abs(path.stat().st_mtime - latest_on.stat().st_mtime))]
    for folder in folders:
        if not folder.is_dir() or not (folder / 'events.jsonl').is_file():
            parser.error(f'Expected a log folder with events.jsonl: {folder}')
    app = QtWidgets.QApplication(sys.argv[:1])
    app.setStyleSheet('QMainWindow, QWidget { background-color: #ffffff; color: #172b39; } '
                      'QPushButton { background-color: #f4f8f9; border: 1px solid #b5c5ca; padding: 4px; } '
                      'QPushButton:hover { background-color: #e1eff1; } '
                      'QTabBar::tab { background: #eef3f4; padding: 8px 18px; } '
                      'QTabBar::tab:selected { background: #ffffff; border-bottom: 2px solid #198b92; }')
    window = ScanWindow(ScanLog(folders[0]), ScanLog(folders[1]))
    window.show()
    return app.exec_()


if __name__ == '__main__':
    sys.exit(main())
