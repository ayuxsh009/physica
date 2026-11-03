string class_name
float32 confidence             # 1.0 for classical CV (rule-based, not a probability)
int32 track_id
sensor_msgs/RegionOfInterest bbox
geometry_msgs/Point centroid_px
float32 bearing_rad            # from camera intrinsics
float32 distance_m             # NaN if unknown; fused from LiDAR at matching bearing
string detector                # "classical" | "onnx:yolox_nano"
