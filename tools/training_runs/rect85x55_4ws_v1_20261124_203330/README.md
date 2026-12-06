# 新矩形机器人DUNE训练：rect85x55_4ws_v1

本任务按厘米解释输入尺寸，换算为米记录：长0.85、宽0.55、高0.87，前轮距0.46、后轮距0.49、轴距0.42。DUNE训练使用长宽构成的二维矩形，参考点先取矩形中心，训练配置wheelbase=0.0不是物理轴距。

独立配置：`/home/xiapilang/work/mvp_ws/src/neupan_cpp/neupan_cpp_ros1/config/rect85x55_dune_train.yaml`。原活动训练配置也已改用新输出名；旧FW-mini模型目录和部署权重不覆盖。

## 当前任务

- 模型输出目录：`/home/xiapilang/work/mvp_ws/src/neupan_cpp/tools/model/rect85x55_4ws_v1`
- 后台PID：`7183`
- 运行状态：本目录[status.json](status.json)，模型目录另有run.json。
- 完整输出日志：[train.log](train.log)
- 10万随机样本、5000轮配置、batch=256、学习率5e-5、随机种子42。
- CPU训练，2个计算线程，nice=10；已脱离终端运行，关闭日志查看窗口不会停止训练。

查看日志：

```bash
tail -f /home/xiapilang/work/mvp_ws/src/neupan_cpp/tools/training_runs/rect85x55_4ws_v1_20261124_203330/train.log
```

权重在模型目录保存为model_0.pth、model_500.pth至model_5000.pth；验证损失在results.txt。训练完成后自动导出 `/home/xiapilang/work/mvp_ws/src/neupan_cpp/tools/model/rect85x55_4ws_v1/rect85x55_4ws_v1.bin`，不写入当前FW-mini部署目录，也不自动上传/使能实车。尚未完成时不能把现有model_0.pth当成最终模型。

## 不覆盖与范围

训练入口通过原子新建目录分配输出名；以后同名训练自动使用_1、_2等后缀，旧目录不复用。原模型16个文件的启动前后哈希记录为[old_models_before.json](old_models_before.json)与[old_models_after_start.json](old_models_after_start.json)。

前后轮距不同的真实运动学、转角/轮速限制以及底盘控制接口需单独适配。这里仅训练新轮廓的DUNE；高度和轴距/轮距作为车辆元数据保存，不参与二维DUNE损失，旧FW-mini运行参数未改。

## 入口验证

正式任务前，用20个样本、1次迭代检查了训练→独立checkpoint→NPTF导出链路，并对1000个相同点核对Python与C++MLP输出。最大差3.73e-7，低于1e-4门限，记录在[smoke_cpp_check.json](smoke_cpp_check.json)。烟测权重移至本目录smoke_model，不是正式模型；该测试只验证链路/实现一致性，不代表训练后的几何精度或实车验证。
