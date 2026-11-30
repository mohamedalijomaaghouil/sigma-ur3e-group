"""Image sources without ROS: still images, a folder, a video file or a webcam.

Each frame carries its own acquisition stamp so the detector never has to guess it:
- still images: None (no acquisition time is known);
- video file: position in the video (CAP_PROP_POS_MSEC), in seconds from the start;
- webcam: host wall clock (time.time()) right after the grab, an approximation of exposure time.
"""
from __future__ import annotations

import time
from dataclasses import dataclass
from pathlib import Path
from typing import Iterator, Optional

import cv2
import numpy as np

IMAGE_EXTENSIONS = ('.png', '.jpg', '.jpeg', '.bmp', '.tif', '.tiff')


@dataclass
class Frame:
    index: int
    image: np.ndarray          # BGR uint8
    stamp: Optional[float]     # [s]
    source: str                # file name or device


def iter_images(path: str) -> Iterator[Frame]:
    p = Path(path)
    files = [p] if p.is_file() else sorted(f for f in p.iterdir() if f.suffix.lower() in IMAGE_EXTENSIONS)
    if not files:
        raise FileNotFoundError(f'no images in {path}')
    for i, f in enumerate(files):
        img = cv2.imread(str(f), cv2.IMREAD_COLOR)
        if img is None:
            raise IOError(f'cannot read {f}')
        yield Frame(i, img, None, f.name)


def iter_video(path: str, max_frames: Optional[int] = None) -> Iterator[Frame]:
    cap = cv2.VideoCapture(str(path))
    if not cap.isOpened():
        raise IOError(f'cannot open video {path}')
    try:
        i = 0
        while max_frames is None or i < max_frames:
            ok, img = cap.read()
            if not ok:
                break
            yield Frame(i, img, cap.get(cv2.CAP_PROP_POS_MSEC) / 1000.0, Path(path).name)
            i += 1
    finally:
        cap.release()


def iter_webcam(index: int = 0, max_frames: Optional[int] = None, width: Optional[int] = None,
                height: Optional[int] = None) -> Iterator[Frame]:
    cap = cv2.VideoCapture(index)
    if not cap.isOpened():
        raise IOError(f'cannot open webcam {index}')
    if width:
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    if height:
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    try:
        i = 0
        while max_frames is None or i < max_frames:
            ok = cap.grab()
            stamp = time.time()
            if not ok:
                break
            ok, img = cap.retrieve()
            if not ok:
                break
            yield Frame(i, img, stamp, f'webcam{index}')
            i += 1
    finally:
        cap.release()
