**Blok 1 — klasik:**

> **## Vision — gate, waypoint & marker detection (classical)**
> Gate frames, waypoints, and the path line are all the **same orange** (RGB 233,146,17 — Benner/Flexi Korea) on a green field → very high contrast. Landing pad is solid **red** (255,0,0) or **blue** (0,0,255).
> - **Default to a classical HSV pipeline for detecting & locating gates/waypoints/line/pad — no training, no dataset.** Convert to HSV, threshold the target color (calibrate HSV *ranges* per session — don't hardcode RGB, outdoor light shifts), find contours, fit the rectangle, estimate pose from the 4 corners via `cv2.solvePnP` using the known gate opening 1500×1500 mm.
> - This classical path owns gate **position + approach/alignment**, red-box drop target, line-following, and landing-pad detection.
> - Keep detectors isolated & swappable: `vision/gate.py`, `vision/line.py`, `vision/target.py`. Callers consume pose/offset outputs, never raw frames.
> - **Color alone cannot tell Single vs Double vs Triple** (that's structure, not color). Classify gate *type* geometrically first (count openings / corridor width). Escalate to the YOLO path below **only** if geometric classification proves unreliable in field tests.

**Blok 2 — Ultralytics/YOLO:**

> **## Vision — gate-type detection (YOLO path, conditional)**
> Use a trained detector — mainly to classify gate **type** (single/double/triple).
> - **Model:** YOLOv8n only (Jetson Nano = 4 GB + thermally limited). Input ≤ 416×416. **Classes:** `single_gate`, `double_gate`, `triple_gate`.
> - **Training is OFF-device (Google Colab), never on the Jetson.** When this path is requested, generate `notebooks/main.ipynb` for Colab that: installs `ultralytics`; loads the dataset (Roboflow export or a `datasets/gates/` YOLO-format folder + `data.yaml`); trains `yolov8n` via `model.train(...)`; runs a validation/inference cell on sample images to confirm; then **exports ONNX** with `model.export(format='onnx', opset=12, imgsz=416)` (opset ≤13 for TensorRT 8.2 / JetPack 4.6).
> - **Inference is ON the Jetson via TensorRT — never the raw PyTorch/Ultralytics runtime on the Nano.** Build the `.engine` **on the Nano itself** from the `.onnx` (`trtexec --onnx=gate.onnx --saveEngine=gate.engine --fp16`) — TensorRT engines are device/version-specific and **not portable**. Put inference in `vision/gate_yolo.py` using the TensorRT Python API (or `onnxruntime-gpu` if available), behind the **same interface as `vision/gate.py`** so the method swaps without touching callers.
> - Store weights/`.onnx`/`.engine` in `models/`, tracked with **Git LFS**.