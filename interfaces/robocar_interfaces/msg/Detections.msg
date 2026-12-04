# Everything found in one camera frame. Published for every processed frame, also when
# nothing was found, with the image's header.
std_msgs/Header header
uint32 image_width
uint32 image_height
float32 inference_ms      # time the GPU model took for this frame
robocar_interfaces/Detection[] detections
