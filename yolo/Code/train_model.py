from ultralytics import YOLO

if __name__ == "__main__":
    # 使用绝对路径加载预训练模型
    model = YOLO(r"/home/ninz/Desktop/Deeplearning/ultralytics-main/model/yolo11s-seg.pt")
    
    model.train(
        data=r"/home/ninz/Desktop/Deeplearning/ultralytics-main/ultralytics/cfg/datasets/brake_dataset_seg.yaml",
        epochs=150,           # 训练轮数，配合 patience 自动早停
        patience=30,          # 连续指定轮数无提升时提前停止
        imgsz=640,            # 训练输入分辨率
        batch=-1,             # AutoBatch 自动选择 batch size
        # batch=32,           # 固定 batch size 备选配置
        rect=False,           # 使用方形训练输入
        cache='ram',          # 将数据缓存到内存以降低 IO 开销
        workers=16,           # 数据加载进程数
        device=0,             # 指定单卡
        project='runs/train', # 规范输出路径
        name='brake_seg_s'    # 训练任务名称
    )
