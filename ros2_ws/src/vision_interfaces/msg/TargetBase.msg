# 单个 base 坐标系目标
# 该消息由 vision_coordinate_transformer 节点发布

# 继承自原始检测目标的编号
int32 index

# 目标类别名称，例如 "brake"
string class_name

# 检测置信度，范围通常为 0.0 ~ 1.0
float64 confidence

# 目标在相机坐标系下的位置，单位：m
geometry_msgs/Point camera_point

# 目标在机械臂 base 坐标系下的位置，单位：m
geometry_msgs/Point base_point