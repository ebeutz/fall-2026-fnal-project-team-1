# One object found in a camera image (robocar-detector).
string class_name         # COCO name ("person", "car", "stop sign", ...) or "traffic cone"
int32 class_id            # model class index; -1 for the colour cone detector
float32 score             # 0..1
string source             # "yolo" (GPU model) or "color" (cone colour detector)

# Box in pixels of the colour image (oakd/rgb/image_raw).
float32 x_min
float32 y_min
float32 x_max
float32 y_max

# Where it is relative to the car (base_link: x forward from the rear axle, y left).
# NaN when unknown (no depth and no size estimate).
float32 distance          # m, straight-line from the camera
float32 bearing           # rad, + = left
float32 x                 # m, forward
float32 y                 # m, left
bool distance_from_depth  # true: stereo depth; false: estimated from the box size
bool in_path              # inside the band the car sweeps ahead (within in_path_range)
