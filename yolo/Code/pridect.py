import cv2
import numpy as np
from ultralytics import YOLO
from pathlib import Path

# ====================== 可调参数（集中在这里） ======================
# 路径参数（自动使用当前仓库 YOLO 目录）
YOLO_DIR = Path(__file__).resolve().parents[1]
MODEL_PATH = YOLO_DIR / 'model' / 'best.pt'
SOURCE_DIR = YOLO_DIR / 'Image'
OUTPUT_DIR = YOLO_DIR / 'output'

# 推理参数（最重要）
# CONF_THRESHOLD: 置信度阈值(0~1)
# - 越高：越严格，误检少，但可能漏检
# - 越低：更容易检出目标，但误检会增加
# - 常用建议：0.6 ~ 0.9
CONF_THRESHOLD = 0.8
# RETINA_MASKS: 是否启用高分辨率掩码
# - True: 掩码边缘更细，中心点更稳定(推荐)
# - False: 速度更快，但掩码精度稍差
RETINA_MASKS = True

# 掩码后处理参数
# MORPH_KERNEL_SIZE: 开运算卷积核大小(建议奇数: 3/5/7)
# - 越大：去小噪点更强，但可能把细小目标抹掉
MORPH_KERNEL_SIZE = 7
# MORPH_ITERATIONS: 开运算迭代次数
# - 越大：去噪更强，但会让掩码收缩更明显
MORPH_ITERATIONS = 2
# MIN_COMPONENT_AREA: 连通域最小面积(像素)
# - 小于该面积的掩码碎片会被丢弃，用于抑制泄漏小块
MIN_COMPONENT_AREA = 1500
# KEEP_ONLY_LARGEST_COMPONENT: 是否只保留最大连通域
# - True: 只保留主体，中心点最稳(推荐)
# - False: 保留所有大于最小面积的连通域
KEEP_ONLY_LARGEST_COMPONENT = True

# 可视化参数
# CENTER_RADIUS: 中心点圆半径(像素)
# - 只影响显示效果，不影响检测结果
CENTER_RADIUS = 7
# MASK_ALPHA: 掩码透明度(0~1)
# - 0: 完全透明；1: 完全不透明
MASK_ALPHA = 0.5
# ===============================================================

# 1. 加载模型
if not MODEL_PATH.exists():
    raise FileNotFoundError(f"模型不存在: {MODEL_PATH}")

model = YOLO(str(MODEL_PATH))

# 2. 路径设置
OUTPUT_DIR.mkdir(parents=True, exist_ok=True)

# 自动扫描 Image 文件夹内常见图片格式
image_suffixes = {'.jpg', '.jpeg', '.png', '.bmp', '.webp'}
image_files = sorted([p for p in SOURCE_DIR.iterdir() if p.is_file() and p.suffix.lower() in image_suffixes])

if not image_files:
    raise FileNotFoundError(f"未在目录中找到图片: {SOURCE_DIR}")

print(f"模型路径: {MODEL_PATH}")
print(f"输入目录: {SOURCE_DIR} (共 {len(image_files)} 张)")
print(f"输出目录: {OUTPUT_DIR}")

# 3. 执行预测
# 注意：将 CONF_THRESHOLD 适当调高（如 0.6+）可以屏蔽大部分幻觉框
results = model.predict(
    source=[str(p) for p in image_files],
    save=False,                # 手动处理并保存，避免重复保存默认结果
    conf=CONF_THRESHOLD,
    retina_masks=RETINA_MASKS
)

print(f"正在通过 CV 算法优化掩码并计算几何中心...")

for r in results:
    # 加载原图用于绘制结果
    img = r.orig_img.copy()
    img_name = Path(r.path).name
    
    if r.masks is not None:
        # 遍历每一个检测到的目标掩码
        for i, mask_data in enumerate(r.masks.data):
            # 将 Tensor 转换为 Numpy 数组 (0 或 1)
            mask = mask_data.cpu().numpy().astype(np.uint8)
            
            # --- CV 算法部分：形态学开运算 ---
            # 卷积核尺寸越大，去噪越强
            kernel = np.ones((MORPH_KERNEL_SIZE, MORPH_KERNEL_SIZE), np.uint8)
            # 开运算：先腐蚀后膨胀。能有效消除孤立的小白点（噪点）
            clean_mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=MORPH_ITERATIONS)

            # 连通域过滤：去掉小碎片，减少掩码泄漏对中心点计算的影响
            num_labels, labels, stats, _ = cv2.connectedComponentsWithStats(clean_mask, connectivity=8)
            filtered_mask = np.zeros_like(clean_mask, dtype=np.uint8)
            if num_labels > 1:
                label_ids = np.arange(1, num_labels)  # 0 是背景
                areas = stats[1:, cv2.CC_STAT_AREA]
                valid_ids = label_ids[areas >= MIN_COMPONENT_AREA]

                if valid_ids.size > 0:
                    if KEEP_ONLY_LARGEST_COMPONENT:
                        largest_id = max(valid_ids, key=lambda cid: stats[cid, cv2.CC_STAT_AREA])
                        filtered_mask[labels == largest_id] = 1
                    else:
                        for cid in valid_ids:
                            filtered_mask[labels == cid] = 1
                else:
                    # 没有符合面积阈值的连通域时回退到 clean_mask，避免空结果
                    filtered_mask = clean_mask
            else:
                filtered_mask = clean_mask
            
            # --- 计算几何中心 ---
            M = cv2.moments(filtered_mask)
            if M["m00"] != 0:
                cX = int(M["m10"] / M["m00"])
                cY = int(M["m01"] / M["m00"])
                
                # 在图上绘制中心点（绿色圆点）
                cv2.circle(img, (cX, cY), CENTER_RADIUS, (0, 255, 0), -1)
                # 标注坐标文字
                cv2.putText(img, f"({cX}, {cY})", (cX + 10, cY - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
                
                print(f"图片 {img_name} 目标 {i} 中心: x={cX}, y={cY}")

            # (可选) 绘制半透明掩码覆盖层，方便观察清理后的效果
            color_mask = np.zeros_like(img)
            valid_mask = filtered_mask.astype(np.uint8) != 0
            color_mask[valid_mask] = [255, 0, 0] # 蓝色掩码
            img = cv2.addWeighted(img, 1.0, color_mask, MASK_ALPHA, 0)

    # 保存处理后的图片
    save_path = OUTPUT_DIR / img_name
    cv2.imwrite(str(save_path), img)

print(f"完成！优化后的结果已保存至: {OUTPUT_DIR}")