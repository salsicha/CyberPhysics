import math
import os
import time
import urllib.request
from collections import OrderedDict

import cv2
import numpy as np

from synthetic_world import METERS_PER_DEG_LAT, latlon_to_local, satellite_rgb


WEB_MERCATOR_LIMIT = 85.05112878


def latlon_to_tile(lat, lon, zoom):
    lat = max(-WEB_MERCATOR_LIMIT, min(WEB_MERCATOR_LIMIT, lat))
    scale = 2 ** zoom
    x = (lon + 180.0) / 360.0 * scale
    lat_rad = math.radians(lat)
    y = (
        1.0 - math.asinh(math.tan(lat_rad)) / math.pi
    ) / 2.0 * scale
    return x, y


def tile_pixel_to_latlon(tile_x, tile_y, pixel_x, pixel_y, zoom, size=256):
    scale = 2 ** zoom
    world_x = (tile_x + pixel_x / size) / scale
    world_y = (tile_y + pixel_y / size) / scale
    lon = world_x * 360.0 - 180.0
    lat = math.degrees(math.atan(math.sinh(math.pi * (1.0 - 2.0 * world_y))))
    return lat, lon


def ground_resolution_m(lat, zoom):
    return 156543.03392804097 * math.cos(math.radians(lat)) / (2 ** zoom)


class _OnnxKeypointDetector:
    """Pluggable ONNX keypoint extractor (e.g. SuperPoint or ALIKED).

    Expects an ONNX model taking a float32 ``[1, 1, H, W]`` grayscale image in
    ``[0, 1]`` and returning ``(keypoints [1, N, 2], descriptors [1, N, D])`` (or
    ``[N, 2]`` / ``[N, D]``). When ``onnxruntime`` is unavailable or the model
    cannot be loaded, raises ``RuntimeError`` with an explicit setup message.
    """

    def __init__(self, model_path, max_features=1500):
        if not model_path or not os.path.exists(model_path):
            raise ValueError(
                'ONNX_LIGHTGLUE backend requires an existing matcher_model_path')
        try:
            import onnxruntime as ort
        except ImportError as exc:
            raise RuntimeError(
                'ONNX_LIGHTGLUE backend requires onnxruntime') from exc
        self.session = ort.InferenceSession(
            model_path, providers=['CPUExecutionProvider'])
        self.input_name = self.session.get_inputs()[0].name
        self.max_features = int(max_features)

    def detect_and_compute_arrays(self, image):
        tensor = image.astype(np.float32) / 255.0
        tensor = tensor[np.newaxis, np.newaxis, :, :]
        outputs = self.session.run(None, {self.input_name: tensor})
        points = np.asarray(outputs[0], dtype=np.float32)
        descriptors = np.asarray(outputs[1], dtype=np.float32)
        if points.ndim == 3:
            points = points[0]
        if descriptors.ndim == 3:
            descriptors = descriptors[0]
        if len(points) > self.max_features:
            points = points[:self.max_features]
            descriptors = descriptors[:self.max_features]
        if len(points) == 0:
            return np.empty((0, 2), np.float32), None
        return points, descriptors


class SatelliteTileCache:
    def __init__(self, cache_dir, url_template, zoom, feature_backend='SIFT',
                 max_features=1500, request_timeout=5.0,
                 origin_lat=0.0, origin_lon=0.0, memory_tiles=256,
                 matcher_model_path=''):
        self.cache_dir = cache_dir
        self.url_template = url_template
        self.zoom = zoom
        self.feature_backend = feature_backend.upper()
        self.max_features = max_features
        self.request_timeout = request_timeout
        self.origin_lat = float(origin_lat)
        self.origin_lon = float(origin_lon)
        self.matcher_model_path = str(matcher_model_path or '')
        self.synthetic = str(url_template).startswith('synthetic://')
        self.failed_until = {}
        # Tile features already loaded, most recently used last: every
        # match goes through the same few dozen tiles, and reading them
        # back (JPEG decode and compressed npz) cost as much as matching
        # (tools/wildnav_profile.md). 0 keeps none.
        self.memory_tiles = max(0, int(memory_tiles))
        self._memory = OrderedDict()
        os.makedirs(cache_dir, exist_ok=True)
        self._onnx_detector = None

        if self.feature_backend == 'SIFT':
            self.detector = cv2.SIFT_create(nfeatures=max_features)
            self.norm = cv2.NORM_L2
        elif self.feature_backend == 'ORB':
            self.detector = cv2.ORB_create(nfeatures=max_features)
            self.norm = cv2.NORM_HAMMING
        elif self.feature_backend == 'AKAZE':
            self.detector = cv2.AKAZE_create()
            self.norm = cv2.NORM_HAMMING
        elif self.feature_backend == 'ONNX_LIGHTGLUE':
            self.detector = None
            self._onnx_detector = _OnnxKeypointDetector(
                self.matcher_model_path, max_features=max_features)
            self.norm = cv2.NORM_L2
        else:
            raise ValueError(
                f'Unsupported feature backend: {self.feature_backend}')

    def candidate_tiles(self, lat, lon, search_radius_m, max_tiles):
        center_x, center_y = latlon_to_tile(lat, lon, self.zoom)
        tile_width_m = ground_resolution_m(lat, self.zoom) * 256.0
        radius = max(0, int(math.ceil(search_radius_m / tile_width_m)))
        candidates = []
        scale = 2 ** self.zoom
        for dy in range(-radius, radius + 1):
            for dx in range(-radius, radius + 1):
                distance = dx * dx + dy * dy
                x = (int(center_x) + dx) % scale
                y = max(0, min(scale - 1, int(center_y) + dy))
                candidates.append((distance, x, y))
        candidates.sort()
        return [(x, y) for _, x, y in candidates[:max_tiles]]

    def set_origin(self, lat, lon):
        self.origin_lat = float(lat)
        self.origin_lon = float(lon)

    def _tile_stem(self, x, y):
        # Synthetic tile pixels depend on the origin, and synthetic and real
        # tiles must never collide in a shared cache dir, so both facts are
        # part of the cache key (mirrors the DEM cache naming in demnav's
        # heightmap.py).
        if self.synthetic:
            return (f'synthetic_{self.origin_lat:.4f}_{self.origin_lon:.4f}_'
                    f'{self.zoom}_{x}_{y}')
        return f'{self.zoom}_{x}_{y}'

    def get_features(self, x, y, allow_download=True):
        stem = self._tile_stem(x, y)
        remembered = self._memory.get(stem)
        if remembered is not None:
            self._memory.move_to_end(stem)
            return remembered
        image_path = os.path.join(self.cache_dir, stem + '.jpg')
        feature_path = os.path.join(
            self.cache_dir,
            f'{stem}_{self.feature_backend.lower()}_nf{self.max_features}.npz')

        image = None
        if os.path.exists(image_path):
            image = cv2.imread(image_path, cv2.IMREAD_GRAYSCALE)
        if image is None:
            if not allow_download:
                return None
            image = self._download(x, y, image_path)
        if image is None:
            return None

        if os.path.exists(feature_path):
            try:
                cached = np.load(feature_path)
                return self._remember(stem, (
                    cached['points'], cached['descriptors'], image.shape))
            except (OSError, KeyError, ValueError):
                pass

        points, descriptors = self.describe(image)
        if descriptors is None or len(points) < 4:
            return None
        np.savez_compressed(
            feature_path, points=points, descriptors=descriptors)
        return self._remember(stem, (points, descriptors, image.shape))

    def _remember(self, stem, features):
        if self.memory_tiles:
            self._memory[stem] = features
            self._memory.move_to_end(stem)
            while len(self._memory) > self.memory_tiles:
                self._memory.popitem(last=False)
        return features

    def describe(self, image):
        if self._onnx_detector is not None:
            return self._onnx_detector.detect_and_compute_arrays(image)
        keypoints, descriptors = self.detector.detectAndCompute(image, None)
        if descriptors is None:
            return np.empty((0, 2), np.float32), None
        if len(keypoints) > self.max_features:
            order = np.argsort(
                [-kp.response for kp in keypoints])[:self.max_features]
            keypoints = [keypoints[i] for i in order]
            descriptors = descriptors[order]
        points = np.asarray([kp.pt for kp in keypoints], dtype=np.float32)
        return points, descriptors

    def matcher(self):
        return cv2.BFMatcher(self.norm, crossCheck=False)

    def is_cached(self, x, y):
        stem = self._tile_stem(x, y)
        return os.path.exists(os.path.join(self.cache_dir, stem + '.jpg'))

    def _download(self, x, y, image_path):
        if self.synthetic:
            image = self._generate_synthetic_tile(x, y)
            cv2.imwrite(image_path, image)
            return image

        key = (x, y)
        now = time.monotonic()
        if self.failed_until.get(key, 0.0) > now:
            return None
        url = self.url_template.format(z=self.zoom, x=x, y=y)
        request = urllib.request.Request(
            url, headers={'User-Agent': 'CyberPhysics-WildNav/1.0'})
        try:
            with urllib.request.urlopen(
                    request, timeout=self.request_timeout) as response:
                payload = response.read()
            image = cv2.imdecode(
                np.frombuffer(payload, dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
            if image is None:
                raise ValueError('tile response was not an image')
            cv2.imwrite(image_path, image)
            return image
        except Exception:
            self.failed_until[key] = now + 60.0
            return None

    def _generate_synthetic_tile(self, x, y, size=256):
        rows, cols = np.indices((size, size), dtype=np.float64)
        scale = 2 ** self.zoom
        world_x = (x + (cols + 0.5) / size) / scale
        world_y = (y + (rows + 0.5) / size) / scale
        lon = world_x * 360.0 - 180.0
        lat = np.degrees(np.arctan(np.sinh(math.pi * (1.0 - 2.0 * world_y))))
        east, north = latlon_to_local(
            lat, lon, self.origin_lat, self.origin_lon)
        rgb = satellite_rgb(east, north)
        return cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
