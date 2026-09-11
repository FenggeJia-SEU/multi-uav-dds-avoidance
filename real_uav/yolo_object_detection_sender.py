#!/usr/bin/env python3
"""Run an Ultralytics YOLO model and send normalized boxes to Windows by UDP.

This process is intended for the Raspberry Pi/camera side. It never sends a
flight command. The Windows bridge validates every datagram and republishes it
as DDS OBJECT_DETECTION.
"""

import argparse
import ipaddress
import os
import socket
import sys
import time


PROTOCOL = "OBJECT_DETECTION_V1"


def encode_detection(source_id, frame_id, capture_ms, detection_index,
                     detection_count, class_id=0, confidence=0.0,
                     center_x=0.0, center_y=0.0, width=0.0, height=0.0,
                     range_m=-1.0):
    values = [PROTOCOL, source_id, frame_id, capture_ms, detection_index,
              detection_count, class_id, confidence, center_x, center_y,
              width, height, range_m]
    return ",".join(str(value) for value in values).encode("ascii")


def parse_class_map(value):
    mapping = {}
    try:
        for item in value.split(","):
            source, semantic = item.split(":", 1)
            source_id, semantic_id = int(source), int(semantic)
            if source_id < 0 or semantic_id not in (1, 2, 3, 4, 5):
                raise ValueError()
            mapping[source_id] = semantic_id
    except (TypeError, ValueError):
        raise ValueError("class map must use YOLO_ID:SEMANTIC_ID entries")
    if not mapping:
        raise ValueError("class map must not be empty")
    return mapping


def normalized_box_rows(result, max_detections, class_map=None):
    boxes = getattr(result, "boxes", None)
    if boxes is None:
        return []
    xywhn = boxes.xywhn.cpu().tolist()
    confidences = boxes.conf.cpu().tolist()
    classes = boxes.cls.cpu().tolist()
    rows = []
    for index in range(min(len(xywhn), max_detections)):
        raw_class = int(classes[index])
        if class_map is not None and raw_class not in class_map:
            continue
        semantic_class = class_map[raw_class] if class_map is not None else raw_class
        rows.append((semantic_class, float(confidences[index]),
                     *[float(value) for value in xywhn[index]]))
    return rows


def send_result(sock, destination, source_id, frame_id, capture_ms, result,
                max_detections, class_map=None):
    rows = normalized_box_rows(result, max_detections, class_map)
    if not rows:
        sock.sendto(encode_detection(
            source_id, frame_id, capture_ms, 0, 0), destination)
        return 0
    for index, row in enumerate(rows):
        class_id, confidence, center_x, center_y, width, height = row
        sock.sendto(encode_detection(
            source_id, frame_id, capture_ms, index, len(rows), class_id,
            confidence, center_x, center_y, width, height), destination)
    return len(rows)


def parse_source(value):
    try:
        return int(value)
    except ValueError:
        return value


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description="Ultralytics YOLO camera/video -> UDP OBJECT_DETECTION")
    parser.add_argument("--source-id", type=int, required=True,
                        help="UAV/camera identity; must match Windows bridge")
    parser.add_argument("--model", required=True,
                        help="local trained .pt/.onnx model path")
    parser.add_argument("--source", default="0",
                        help="camera index, video path or RTSP URL (default 0)")
    parser.add_argument("--destination-address", required=True,
                        help="trusted Windows IPv4 unicast address")
    parser.add_argument("--destination-port", type=int, default=15011)
    parser.add_argument("--confidence", type=float, default=0.5)
    parser.add_argument("--image-size", type=int, default=640)
    parser.add_argument("--max-detections", type=int, default=16)
    parser.add_argument("--device", default=None,
                        help="Ultralytics device, e.g. cpu or 0")
    parser.add_argument("--classes", help="comma-separated trained class IDs")
    parser.add_argument("--class-map", default="0:2,1:3,2:4,3:5",
                        help="YOLO_ID:semantic_ID map; default oil/tree/building/fire")
    args = parser.parse_args(argv)
    if args.source_id <= 0:
        parser.error("--source-id must be positive")
    if not os.path.isfile(args.model):
        parser.error("--model must be an existing local file")
    try:
        destination = ipaddress.ip_address(args.destination_address)
    except ValueError:
        parser.error("--destination-address must be an IPv4 address")
    if destination.version != 4 or destination.is_multicast or destination.is_unspecified:
        parser.error("--destination-address must be IPv4 unicast")
    if not 1 <= args.destination_port <= 65535:
        parser.error("--destination-port must be in [1, 65535]")
    if not 0.0 <= args.confidence <= 1.0:
        parser.error("--confidence must be in [0, 1]")
    if not 32 <= args.image_size <= 4096:
        parser.error("--image-size must be in [32, 4096]")
    if not 1 <= args.max_detections <= 128:
        parser.error("--max-detections must be in [1, 128]")
    if args.classes:
        try:
            args.classes = [int(value) for value in args.classes.split(",")]
        except ValueError:
            parser.error("--classes must contain comma-separated integers")
    try:
        args.class_map = parse_class_map(args.class_map)
    except ValueError as error:
        parser.error(str(error))
    return args


def main(argv=None):
    args = parse_args(argv)
    try:
        from ultralytics import YOLO
    except ImportError as error:
        print("ultralytics is required: python -m pip install ultralytics",
              file=sys.stderr)
        return 2
    model = YOLO(args.model)
    destination = (args.destination_address, args.destination_port)
    prediction = model.predict(
        source=parse_source(args.source), stream=True, conf=args.confidence,
        imgsz=args.image_size, max_det=args.max_detections,
        classes=args.classes, device=args.device, verbose=False)
    frame_id = 0
    results = iter(prediction)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        while True:
            # Timestamp before capture/inference work. This is deliberately
            # conservative: processing latency consumes the DDS freshness
            # budget instead of making an old frame appear newly captured.
            capture_ms = int(time.time() * 1000)
            try:
                result = next(results)
            except StopIteration:
                break
            frame_id += 1
            count = send_result(sock, destination, args.source_id, frame_id,
                                capture_ms, result, args.max_detections,
                                args.class_map)
            print("[YOLO] source={} frame={} detections={}".format(
                args.source_id, frame_id, count), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
