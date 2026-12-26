#!/usr/bin/env python3
"""Person detection on the RDK X5 BPU using the vendor's YOLO11n model."""

import argparse
from contextlib import ExitStack
from dataclasses import dataclass
import hashlib
import json
import math
import mmap
import os
from pathlib import Path
import struct
import sys
import time

import numpy as np


MODEL_PATH = Path('/app/pydev_demo/02_detection_sample/02_ultralytics_yolo11/'
                  'yolo11n_detect_bayese_640x640_nv12.bin')
SIDE = 640
NV12_SHAPE = (1, SIDE * 3 // 2, SIDE, 1)
AREA = SIDE * SIDE
WIDTH, HEIGHT = 640, 360
PAYLOAD_BYTES = WIDTH * HEIGHT * 3 // 2
HEADER = struct.Struct('<8sQQQIIIIII8x')
SLOT_BYTES = HEADER.size + PAYLOAD_BYTES
MAGIC = b'EVP2NV12'
STRIDES = (8, 16, 32)
CLASSES = 80
BINS = 16
SCORE_THRESHOLD = 0.35
NMS_IOU = 0.45
STAGES = ('preprocess', 'bpu', 'readback', 'postprocess')
SECOND_NS = 1_000_000_000
START_TIMEOUT_NS = 10 * SECOND_NS
STREAM_TIMEOUT_NS = 2 * SECOND_NS
WARMUP_FRAMES = 3


def prepare_image(image):
    import cv2

    if image.ndim != 3 or image.shape[2] != 3 or image.dtype != np.uint8:
        raise ValueError('expected a uint8 BGR image')
    height, width = image.shape[:2]
    if width == 0 or height == 0:
        raise ValueError('image is empty')
    scale = min(SIDE / width, SIDE / height)
    resized_width, resized_height = int(width * scale), int(height * scale)
    if not resized_width or not resized_height:
        raise ValueError('image aspect ratio is too large for letterboxing')
    resized = cv2.resize(image, (resized_width, resized_height), interpolation=cv2.INTER_LINEAR)
    pad_x, pad_y = SIDE - resized_width, SIDE - resized_height
    padded = cv2.copyMakeBorder(resized, pad_y // 2, pad_y - pad_y // 2,
                                pad_x // 2, pad_x - pad_x // 2,
                                cv2.BORDER_CONSTANT, value=(127, 127, 127))
    i420 = cv2.cvtColor(padded, cv2.COLOR_BGR2YUV_I420).reshape(-1)
    nv12 = np.empty_like(i420)
    nv12[:AREA] = i420[:AREA]
    nv12[AREA::2] = i420[AREA:AREA + AREA // 4]
    nv12[AREA + 1::2] = i420[AREA + AREA // 4:]
    return nv12.reshape(NV12_SHAPE), width, height


def prepare_nv12(payload):
    source = np.frombuffer(payload, dtype=np.uint8)
    if source.size != PAYLOAD_BYTES:
        raise ValueError(f'expected {PAYLOAD_BYTES} NV12 bytes, got {source.size}')
    top = (SIDE - HEIGHT) // 2
    nv12 = np.empty((SIDE * 3 // 2, SIDE), dtype=np.uint8)
    # BGR (127, 127, 127) in OpenCV's limited-range YUV conversion.
    nv12[:SIDE].fill(125)
    nv12[SIDE:].fill(128)
    nv12[top:top + HEIGHT] = source[:WIDTH * HEIGHT].reshape(HEIGHT, WIDTH)
    nv12[SIDE + top // 2:SIDE + (top + HEIGHT) // 2] = source[WIDTH * HEIGHT:].reshape(HEIGHT // 2, WIDTH)
    return nv12.reshape(NV12_SHAPE), WIDTH, HEIGHT


def quant_params(info, channels):
    if info.quant_type != 1:
        return None
    scale = np.asarray(info.scale).reshape(-1)
    zero = np.asarray(info.zero_point, dtype=np.float32).reshape(-1)
    if scale.size == zero.size == 1:
        return scale, zero
    if scale.size == zero.size == channels and info.axis in (3, -1):
        return scale, zero
    raise ValueError(f'unsupported quantization for {channels} NHWC channels')


def dequantize(values, quant):
    if quant is None:
        return values
    scale, zero = quant
    return (values.astype(np.float32) - zero) * scale


def select_person_logits(classification, quant, threshold_logit):
    # Screen class 0 first, then check its rank to match the vendor's argmax.
    person_quant = None if quant is None else (quant[0][:1], quant[1][:1])
    person = dequantize(classification[:, 0], person_quant)
    candidates = np.flatnonzero(person >= threshold_logit)
    ranked = dequantize(classification[candidates], quant)
    indices = candidates[np.argmax(ranked, axis=1) == 0]
    return indices, person[indices]


def person_nms(boxes, scores, iou_threshold):
    order = scores.argsort()[::-1]
    left, top, right, bottom = boxes.T
    areas = (right - left) * (bottom - top)
    keep = []
    while order.size:
        selected = order[0]
        keep.append(selected)
        rest = order[1:]
        width = np.minimum(right[selected], right[rest]) - np.maximum(left[selected], left[rest])
        height = np.minimum(bottom[selected], bottom[rest]) - np.maximum(top[selected], top[rest])
        intersection = np.maximum(width, 0) * np.maximum(height, 0)
        iou = intersection / (areas[selected] + areas[rest] - intersection + 1e-9)
        order = rest[iou < iou_threshold]
    return keep


def output_rows(tensor, grid, channels):
    if tensor.shape[-1:] != (channels,) or tensor.size != grid * grid * channels:
        raise ValueError(f'unexpected stride {SIDE // grid} output shape {tensor.shape} for {channels} channels')
    return tensor.reshape(-1, channels)


def decode_person(tensors, quants, width, height, score_threshold, iou_threshold):
    threshold_logit = -np.log(1 / score_threshold - 1)
    box_groups, score_groups = [], []
    weights = np.arange(BINS, dtype=np.float32)
    for level, stride in enumerate(STRIDES):
        grid = SIDE // stride
        cls, box = tensors[2 * level:2 * level + 2]
        cls_quant, box_quant = quants[2 * level:2 * level + 2]
        classification = output_rows(cls, grid, CLASSES)
        regression = output_rows(box, grid, 4 * BINS)
        indices, logits = select_person_logits(classification, cls_quant, threshold_logit)
        if not indices.size:
            continue
        bins = dequantize(regression[indices], box_quant).reshape(-1, 4, BINS)
        probabilities = np.exp(bins - bins.max(axis=2, keepdims=True))
        probabilities /= probabilities.sum(axis=2, keepdims=True)
        distances = (probabilities * weights).sum(axis=2)
        anchors = np.column_stack((indices % grid, indices // grid)) + 0.5
        box_groups.append(np.hstack((anchors - distances[:, :2], anchors + distances[:, 2:])) * stride)
        score_groups.append(1 / (1 + np.exp(-logits)))

    if not box_groups:
        return []
    boxes = np.concatenate(box_groups)
    scores = np.concatenate(score_groups)
    keep = person_nms(boxes, scores, iou_threshold)
    boxes, scores = boxes[keep], scores[keep]
    # The same inverse letterbox and clamp as the official image decoder.
    scale = min(SIDE / width, SIDE / height)
    offsets = np.tile(((SIDE - width * scale) / 2, (SIDE - height * scale) / 2), 2)
    boxes = np.clip((boxes - offsets) / scale, 0, (width, height, width, height))
    return [{'class_id': 0, 'xyxy': box.tolist(), 'score': float(score)}
            for box, score in zip(boxes, scores)]


class PersonDetector:
    def __init__(self, model_path=MODEL_PATH, score_threshold=SCORE_THRESHOLD, nms_iou=NMS_IOU):
        import hbm_runtime

        if not 0 < score_threshold < 1 or not 0 < nms_iou < 1:
            raise ValueError('score and NMS thresholds must be between 0 and 1')
        self.model_path = Path(model_path)
        self.score_threshold = score_threshold
        self.nms_iou = nms_iou
        self.runtime = hbm_runtime.HB_HBMRuntime(str(self.model_path))
        self.model_name, = self.runtime.model_names
        self.input_name, = self.runtime.input_names[self.model_name]
        self.output_names = tuple(self.runtime.output_names[self.model_name])
        if len(self.output_names) != 2 * len(STRIDES):
            raise ValueError('expected six YOLO11n classification and regression outputs')
        self.runtime.set_scheduling_params(priority={self.model_name: 0}, bpu_cores={self.model_name: [0]})
        metadata = self.runtime.output_quants[self.model_name]
        self.quants = tuple(quant_params(metadata[name], channels)
                            for name, channels in zip(self.output_names, (CLASSES, 4 * BINS) * len(STRIDES)))

    def detect_image(self, bgr):
        return self._detect(prepare_image, bgr)

    def detect_nv12(self, payload):
        return self._detect(prepare_nv12, payload)

    def _detect(self, prepare, source):
        start = time.perf_counter_ns()
        nv12, width, height = prepare(source)
        inputs = {self.model_name: {self.input_name: nv12}}
        prepared = time.perf_counter_ns()
        outputs = self.runtime.run(inputs)
        inferred = time.perf_counter_ns()
        tensors = tuple(np.asarray(outputs[self.model_name][name]) for name in self.output_names)
        fetched = time.perf_counter_ns()
        persons = decode_person(tensors, self.quants, width, height, self.score_threshold, self.nms_iou)
        finished = time.perf_counter_ns()
        timestamps = (start, prepared, inferred, fetched, finished)
        return {'persons': persons,
                'timing_ms': {stage: (end - begin) / 1e6
                              for stage, begin, end in zip(STAGES, timestamps, timestamps[1:])}}


@dataclass(frozen=True)
class Frame:
    seq: int
    rx_ns: int
    timestamp_raw: int
    frame_id: int
    payload: bytes


def read_slot_bytes(slot, after_seq):
    magic, seq, rx_ns, raw, frame_id, width, height, size, reserved1, reserved2 = HEADER.unpack_from(slot)
    if not seq:
        return None
    if (magic, width, height, size, reserved1, reserved2) != (MAGIC, WIDTH, HEIGHT, PAYLOAD_BYTES, 0, 0):
        raise ValueError('unsupported latest.nv12 slot header')
    if seq == after_seq:
        return None
    if seq < after_seq:
        raise ValueError(f'capture publish sequence regressed from {after_seq} to {seq}')
    if rx_ns == 0:
        raise ValueError('latest.nv12 slot frame has no receive timestamp')
    return Frame(seq, rx_ns, raw, frame_id, slot[HEADER.size:SLOT_BYTES])


class LatestSlot:
    def __init__(self, path, stack):
        import fcntl

        self.fcntl = fcntl
        self.path = path
        self.stack = stack
        self.source = None
        self.mapping = None

    def poll(self, after_seq):
        if self.mapping is None:
            try:
                source = self.path.open('rb')
            except FileNotFoundError:
                return None
            with ExitStack() as opened:
                opened.enter_context(source)
                size = os.fstat(source.fileno()).st_size
                if size < SLOT_BYTES:
                    return None
                if size != SLOT_BYTES:
                    raise ValueError(f'{self.path} has size {size}, expected {SLOT_BYTES}')
                self.mapping = opened.enter_context(mmap.mmap(source.fileno(), SLOT_BYTES, access=mmap.ACCESS_READ))
                self.source = source
                self.stack.enter_context(opened.pop_all())
        try:
            self.fcntl.flock(self.source.fileno(), self.fcntl.LOCK_SH | self.fcntl.LOCK_NB)
        except BlockingIOError:
            return None
        try:
            return read_slot_bytes(self.mapping, after_seq)
        finally:
            self.fcntl.flock(self.source.fileno(), self.fcntl.LOCK_UN)


def wait_frame(slot, after_seq, deadline_ns, not_before_ns=0):
    while time.monotonic_ns() < deadline_ns:
        frame = slot.poll(after_seq)
        now = time.monotonic_ns()
        if frame is not None:
            if frame.rx_ns > now:
                raise ValueError('capture receive timestamp is ahead of CLOCK_MONOTONIC')
            if frame.rx_ns >= not_before_ns and now - frame.rx_ns < STREAM_TIMEOUT_NS:
                return frame
            after_seq = frame.seq
        remaining_ns = deadline_ns - now
        if remaining_ns > 0:
            time.sleep(min(0.002, remaining_ns / SECOND_NS))
    return None


def save_sample(directory, name, sample):
    import cv2

    frame, persons = sample
    nv12 = np.frombuffer(frame.payload, dtype=np.uint8).reshape(HEIGHT * 3 // 2, WIDTH)
    image = cv2.cvtColor(nv12, cv2.COLOR_YUV2BGR_NV12)
    for person in persons:
        left, top, right, bottom = (round(value) for value in person['xyxy'])
        cv2.rectangle(image, (left, top), (right, bottom), (68, 230, 90), 2)
        cv2.putText(image, f"person {person['score']:.2f}", (left, max(14, top - 5)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (68, 230, 90), 1, cv2.LINE_AA)
    encoded, jpeg = cv2.imencode('.jpg', image)
    if not encoded:
        raise OSError(f'could not encode {name}.jpg')
    path = directory / f'{name}.jpg'
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, 'wb') as output:
        os.fchmod(output.fileno(), 0o600)
        output.write(jpeg.tobytes())


def live(detector, seconds, directory):
    duration_ns = round(seconds * SECOND_NS)
    first = middle = last = best = None
    best_score = -1.0
    window_start = None
    count = person_frames = skipped = warmed = 0
    timings = {stage: [] for stage in STAGES}
    error = None
    with detector.model_path.open('rb') as model:
        model_hash = hashlib.sha256(model.read()).hexdigest()
    try:
        with ExitStack() as stack, (directory / 'detections.jsonl').open('w', encoding='utf-8') as log:
            slot = LatestSlot(directory / 'latest.nv12', stack)
            last_seq = 0
            for _ in range(WARMUP_FRAMES):
                frame = wait_frame(slot, last_seq, time.monotonic_ns() + START_TIMEOUT_NS)
                if frame is None:
                    raise TimeoutError('no new capture frame during warmup')
                detector.detect_nv12(frame.payload)
                last_seq = frame.seq
                warmed += 1
            frame = wait_frame(slot, last_seq, time.monotonic_ns() + START_TIMEOUT_NS, time.monotonic_ns())
            if frame is None:
                raise TimeoutError('no fresh capture frame after warmup')
            window_start = frame.rx_ns
            window_end = window_start + duration_ns
            while frame is not None and frame.rx_ns < window_end:
                result = detector.detect_nv12(frame.payload)
                persons = result['persons']
                row = {'seq': frame.seq, 'frame_id': frame.frame_id, 'rx_ns': frame.rx_ns,
                       'timestamp_raw': frame.timestamp_raw, **result}
                log.write(json.dumps(row, allow_nan=False) + '\n')
                count += 1
                person_frames += bool(persons)
                for stage, elapsed in result['timing_ms'].items():
                    timings[stage].append(elapsed)
                if last is not None:
                    skipped += frame.seq - last[0].seq - 1
                last = (frame, persons)
                if first is None:
                    first = last
                if middle is None and frame.rx_ns >= window_start + duration_ns // 2:
                    middle = last
                if persons and persons[0]['score'] > best_score:
                    best = last
                    best_score = persons[0]['score']
                stale_at = frame.rx_ns + STREAM_TIMEOUT_NS
                frame = wait_frame(slot, frame.seq, min(window_end, stale_at), frame.rx_ns + 1)
                if frame is None and stale_at < window_end:
                    raise TimeoutError(f'capture stream stopped after sequence {last[0].seq}')
    except (Exception, KeyboardInterrupt) as exc:
        error = exc

    samples = {'first': first, 'middle': middle, 'last': last, 'best': best}
    sample_sequences = {}
    try:
        for name, sample in samples.items():
            if sample is not None:
                save_sample(directory, name, sample)
                sample_sequences[f'{name}.jpg'] = sample[0].seq
    except Exception as exc:
        if error is None:
            error = exc
    percentiles = {}
    for stage, values in timings.items():
        if values:
            percentiles[stage] = dict(zip(('p50', 'p95', 'p99'), np.percentile(values, (50, 95, 99)).tolist()))
    elapsed_s = seconds if error is None else (
        (last[0].rx_ns - window_start) / SECOND_NS if last is not None else 0)
    summary = {'status': 'complete' if error is None else 'incomplete',
               'error': None if error is None else str(error) or type(error).__name__,
               'backend': 'hbm_runtime', 'model': str(detector.model_path), 'model_sha256': model_hash,
               'input': 'NV12 640x640', 'score_threshold': detector.score_threshold, 'nms_iou': detector.nms_iou,
               'requested_seconds': seconds, 'elapsed_seconds': elapsed_s, 'window_start_ns': window_start,
               'warmup_frames': warmed, 'frames': count, 'person_frames': person_frames,
               'skipped_sequences': skipped, 'fps': count / elapsed_s if elapsed_s else None,
               'timing_ms': percentiles, 'samples': sample_sequences,
               'best_score': best_score if best is not None else None}
    (directory / 'summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    if error is not None:
        raise error
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--image', type=Path)
    mode.add_argument('--live', action='store_true')
    parser.add_argument('--seconds', type=float, default=60)
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds < 1e-9:
        parser.error('--seconds must be a positive finite duration')
    try:
        if args.image is not None:
            import cv2

            image = cv2.imread(str(args.image))
            if image is None:
                raise ValueError(f'could not read {args.image}')
            result = PersonDetector().detect_image(image)
        else:
            result = live(PersonDetector(), args.seconds, Path.cwd())
        print(json.dumps(result, allow_nan=False), flush=True)
    except KeyboardInterrupt:
        return 130
    except Exception as exc:
        print(f'detect.py: {exc}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
