# Everything found in one camera frame. Published for every processed frame, also when
# nothing was found, with the image's header.
std_msgs/Header header
uint32 image_width
uint32 image_height
# Time the GPU model took for this frame (ms). 0: the model did not see the frame (still
# loading, or failed): only the cone colours were looked at, nobody looked for people.
float32 inference_ms
robocar_interfaces/Detection[] detections
