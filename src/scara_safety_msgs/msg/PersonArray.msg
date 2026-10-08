# Published once per processed camera frame, EVEN WHEN EMPTY (an empty array is a positive "nobody seen").
std_msgs/Header header            # stamp = camera frame acquisition time, frame_id = base_link
bool perception_valid             # false => camera blinded / depth invalid / TF missing; consumers must treat as FAULT
float32 valid_depth_ratio         # fraction of valid depth pixels in the frame
float32 processing_latency_s      # node processing time for this frame
PersonDetection[] detections
