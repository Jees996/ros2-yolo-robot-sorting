# 一帧三维检测结果
# header.stamp 表示该帧检测结果产生的时间
# header.frame_id 表示 camera_point 所属坐标系，例如 "camera_optical_frame"

std_msgs/Header header

# 当前帧中的所有检测目标
Detection3D[] detections