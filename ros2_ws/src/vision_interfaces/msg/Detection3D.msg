# 单个三维检测目标
# 该消息由 YOLO 节点发布，用于描述目标在相机坐标系下的位置

# 目标在当前检测结果数组中的编号
int32 index

# 目标类别名称，例如 "brake"
string class_name

# 检测置信度，范围通常为 0.0 ~ 1.0
float64 confidence

# 目标中心点像素坐标，单位：pixel
float64 center_u
float64 center_v

# 目标在相机坐标系下的三维坐标，单位：m
geometry_msgs/Point camera_point

# 深度值，单位：m
# 通常等于 camera_point.z，保留该字段是为了兼容和调试
float64 depth