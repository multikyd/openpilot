# Offline intersection review

Use a local segment containing fcamera.hevc, ecamera.hevc and rlog.zst.
Install PyAV, OpenCV with DNN and NMSBoxesBatched, NumPy and zstandard in the replay environment.
Supply the [OpenCV Zoo YOLOX model](https://huggingface.co/opencv/object_detection_yolox/blob/main/object_detection_yolox_2022nov.onnx).
The reviewed model has SHA256 c5c2d13e59ae883e6af3b45daea64af4833a4951c92d116ec270d9ddbe998063.
Weights and recordings are excluded from the repository.

    python -m openpilot.tools.replay.intersection_review SEGMENT MODEL.onnx --start 12 --end 32 > observations.jsonl

Rows are grouped by camera. Align by t in seconds from the first narrow frame.
Signal silhouettes are assessed on narrow frames after a tracked pair changes color.
Small or saturated symbols are unresolved. Even a round candidate does not identify
the applicable lane. Multiple green pairs indicate possible ambiguity. A single pair
does not rule out an adjacent signal.

Every fifth frame includes candidate objects as [class, score, x, y, width, height]
in source pixels. Overlapping wide-camera crops can duplicate detections.
Lateral candidates describe horizontal box displacement during standstill.
These measurements cannot establish whether a pedestrian or vehicle will cross the path.
Missing objects, missed frames and occlusions provide no evidence of clearance.
This tool does not publish commands or authorize motion.
