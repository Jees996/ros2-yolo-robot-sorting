from ultralytics import YOLO

# 1. 加载训练好的实例分割模型
model_path = '/home/ninz/Desktop/Deeplearning/ultralytics-main/runs/segment/runs/train/brake_seg_s2/weights/best.pt'
model = YOLO(model_path)

# 2. 指定要预测的无标签图片文件夹路径
source_dir = '/home/ninz/Desktop/Deeplearning/Dataset/images'

# 3. 执行预测，并保存为标注格式
print(f"开始对文件夹进行半自动标注: {source_dir}")
results = model.predict(
    source=source_dir,
    save=True,       # 保存带掩码的预测图片
    save_txt=False,   # 保存多边形坐标标签
    save_conf=False,  # 保存置信度分数
    conf=0.45,       # 置信度阈值
    retina_masks=True,  # 使用高分辨率掩码
    show=False       
)

print("完成！")
