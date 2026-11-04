# 测试

## 单元测试

```bash
python -m unittest discover -s tests -p 'test_*.py'
```

6份文件、79项检查，覆盖坐标与连续参考、预测续期、相机所有者门控、缓冲和协议、执行记录。使用内存图像、数学模型和本地子进程，不打开CAN。冻结缓冲从vendor读取并核验哈希。

## 集成测试

integration集中8份需要原部署SDK、机器人资源或OpenCV的回归文件，覆盖原生CAN替身、启动反馈、夹爪/抓取、录像及承载。test_controller.py、test_scoped_runtime.py也提供复用的原控制装配夹具。

这些套件需要原Ubuntu环境、基线清单所指向的资源和旧记录。本次Windows目录整理未重新运行集成测试；上方单元测试命令不执行这些文件。
