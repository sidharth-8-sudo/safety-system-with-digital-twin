# One detected person (or unknown object) expressed in the robot frame (header.frame_id = base_link)
std_msgs/Header header
string label                      # "person" | "object"
string source                     # "yolo" | "depth_intrusion"
float32 confidence
int32 track_id                    # -1 if untracked
geometry_msgs/Point centroid      # median of the person's 3D points
geometry_msgs/Point closest_point # body point closest to the robot (used for zone decisions)
float32 horizontal_radius         # body half-width estimate [m]
uint32 num_points                 # number of valid depth points behind the detection
