# Conveyor + overhead camera + YOLOv8 (ROS 2 Jazzy, Gazebo Harmonic, Docker)

Objects (red cube, green bar, blue cylinder, yellow capsule) are spawned at one end of a
conveyor, drift under a fixed overhead camera, and are removed at the other end.
A YOLOv8 node detects them and publishes boxes plus their (x, y) position on the belt in
the world frame, which is what a robot arm would later use for picking.

```
Gazebo ──ros_gz_bridge──> /camera/image, /camera/camera_info, /clock
                              │
          conveyor_spawner    ├─> dataset_collector  (auto-labels -> /data/dataset)
          (gz service)        └─> yolo_detector ──> /yolo/detections (Detection2DArray)
                                                └─> /yolo/image_annotated
```

## 1. Build and run

```bash
xhost +local:docker                      # allow the container to open GUI windows
docker compose build
docker compose up                        # Gazebo GUI + spawner + detector
```
NVIDIA GPU: `docker compose -f docker-compose.yml -f docker-compose.nvidia.yml up`
(the default uses CPU software rendering, which works but is slower).

View the camera stream with detections (second terminal):
```bash
docker compose run --rm sim ros2 run rqt_image_view rqt_image_view /yolo/image_annotated
```
Before training, the detector falls back to COCO `yolov8n.pt`, which does not know these
shapes. That only proves the pipeline works. Next step: train.

## 2. Collect a dataset (auto-labeled)

```bash
docker compose run --rm sim ros2 launch conveyor_yolo sim.launch.py \
    collect:=true detect:=false interval:=1.0
# add headless:=true to run without the GUI
```
It saves up to 1500 frames to `./data/dataset` (YOLO format + `data.yaml`) and skips frames
where an object is cut off by the image border. Stop with Ctrl+C whenever you have enough.
Lower `interval` (seconds between spawns) to collect faster.

## 3. Train

```bash
docker compose run --rm sim yolo detect train \
    data=/data/dataset/data.yaml model=yolov8n.pt epochs=50 imgsz=640 \
    hsv_h=0.0 project=/data/runs name=conveyor exist_ok=True
```
`hsv_h=0.0` matters: hue augmentation would change an object's color and so its class.
Weights end up in `./data/runs/conveyor/weights/best.pt`.

## 4. Run detection with your model

```bash
docker compose up        # default model path is /data/runs/conveyor/weights/best.pt
ros2 topic echo /yolo/detections   # class, score, bbox, x/y on belt in world frame
```

## How the 3D position is computed

The camera is at (0, 0, 1.0) looking straight down. Image right = +X world, image down = -Y
world. For a pixel (u, v) and the belt-plane distance d = cam_z - object_z:

    x = cam_x + (u - cx) * d / fx
    y = cam_y - (v - cy) * d / fy

`object_z` (default 0.13 m, belt top 0.10 + about half an object) is a fixed assumption. For
varying heights, switch the camera to `rgbd_camera` and read depth at (u, v).

## Tunables

| What | Where |
|---|---|
| Belt speed, spawn interval | launch args `speed:=0.4 interval:=1.5` |
| Camera pose / FOV / resolution | `worlds/conveyor_world.sdf` (if you move the camera, update `cam_xyz` in the detector) |
| Object classes, sizes, colors | `conveyor_yolo/common.py` (also update `HUES` in `collector.py`) |

## Known limitations / things to check first

- **Labels come from color thresholding**, so each class is tied to a color. Fine for a first
  model. For randomized colors/textures, replace the collector with Gazebo's
  `boundingbox_camera` sensor.
- Objects move via the `VelocityControl` plugin (no belt friction physics). If they don't move,
  check `gz topic -l | grep cmd_vel` and see the plugin docs for your Gazebo version.
- If `camera_info` doesn't arrive, `gz topic -l | grep camera` shows the actual topic names;
  adjust the bridge lines in `launch/sim.launch.py`.
- Headless on CPU-only hosts needs EGL (installed); if it fails, run with the GUI via X11.
