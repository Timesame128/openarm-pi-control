# 冻结底层依赖

frozen_robot保留95项基线文件的原相对路径和字节，与config/baseline_manifest.json的哈希对应。其中含原计划和验收绑定的源码、测试和少量验收JSON，集中放在此目录用于校验与追溯。

```bash
python -m openarm_control verify-baseline --robot-root vendor/frozen_robot
```

新开发在src/openarm_control进行。修改冻结文件需同步处理原计划、验收和准备的绑定关系。
