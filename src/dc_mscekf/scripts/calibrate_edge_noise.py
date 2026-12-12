#!/usr/bin/env python3
"""用开发 trial 的完全可见几何真值统计检测中心/半宽残差；不自动改参数。"""
import argparse
import csv
import json
from pathlib import Path
import numpy as np
import yaml


def calibrate(dataset):
    camera = yaml.safe_load((dataset / 'metadata/camera.yaml').read_text())['camera']
    residuals = []
    with (dataset / 'observation.csv').open() as stream:
        for row in csv.DictReader(stream):
            if row['raw_valid'] != 'True' or row['bbox_truth_gazebo_valid'] != 'True':
                continue
            truth = np.array([float(row['bbox_truth_gazebo_' + k]) for k in ('xmin', 'ymin', 'xmax', 'ymax')])
            raw = np.array([float(row['bbox_raw_' + k]) for k in ('xmin', 'ymin', 'xmax', 'ymax')])
            if not np.isfinite(np.r_[truth, raw]).all():
                continue
            if truth[0] < 0 or truth[1] < 0 or truth[2] > camera['img_width'] or truth[3] > camera['img_height']:
                continue
            delta = raw - truth
            residuals.append([(delta[0]+delta[2])/2, (delta[1]+delta[3])/2,
                              (delta[2]-delta[0])/2, (delta[3]-delta[1])/2])
    if len(residuals) < 2:
        raise ValueError('not enough fully visible matched detections')
    data = np.array(residuals)
    return dict(dataset=str(dataset), count=len(data), columns=['center_x', 'center_y', 'half_x', 'half_y'],
                mean_px=data.mean(axis=0).tolist(), std_px=data.std(axis=0, ddof=1).tolist(),
                median_px=np.median(data, axis=0).tolist(),
                robust_sigma_px=(1.4826*np.median(np.abs(data-np.median(data, axis=0)), axis=0)).tolist(),
                note='Geometrically fully visible targets; raw may still be ROI-truncated. Calibration/time matching errors are included.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dataset', type=Path)
    print(json.dumps(calibrate(parser.parse_args().dataset), indent=2, allow_nan=False))
