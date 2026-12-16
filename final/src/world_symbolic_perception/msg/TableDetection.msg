# Decision of the table learning node (scripts/table_learning_node.py) for one camera image.
std_msgs/Header header        # stamp and frame of the camera image the decision is about

bool model_ready              # false until the node has learned from enough labelled pixels
bool table_visible            # at least min_area of the image is classified as table top
float32 area_fraction         # fraction of the (sampled) pixels classified as table top
float32 center_x              # mean x of those pixels in [-1, 1]; negative is left of centre

uint32 model_version          # increases every time the node retrains
uint32 labelled_frames        # camera frames the node has labelled and learned from so far
