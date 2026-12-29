# 目录与命名约定

[文档首页](README.md) · [实验入口](../experiments/README.md) · [报告索引](reports/README.md)

工程文件和目录用小写英文，单词之间用下划线。录包编号放在末尾并保留前导零。例子中的 `04` 对应 `building_full_04`，`2f` 表示二楼。

| 要添加的内容 | 路径示例 |
| --- | --- |
| ROS 2 包及启动文件 | `src/navlab_bringup/launch/mapping.launch.py` |
| 模块实现 | `src/navlab_localization/src/registration/small_gicp.cpp` |
| 独立实验及单元测试 | `experiments/ground_segmentation/replay_04.py` 和同目录的 `test_replay_04.py` |
| 实验报告及附件 | `docs/reports/terrain_04/approach/README.md`，同目录放 `summary.json`、`timeline.png` |
| 跨页面使用的插图 | `docs/images/frontend_map_2f_04.png` |

单元测试用 `test_<功能>.py`，方便自动发现。需要手动启动 ROS 或指定录包的检查脚本单独运行。保留 `README.md`、`CMakeLists.txt`、`__init__.py` 等标准名称和第三方项目原名。

新的手工实验目录可用 `data/perception/YYYYMMDD_<experiment>/run1/`。保留已有归档名和程序生成的时间戳。复测时另记版本、输入与测量结果。

改名时同步检查导入、构建清单、报告生成器和文档链接。接口变化按[更新清单](module_io.md#更新清单)处理。在仓库根运行 `./navlab.sh test`。只检查文件名、命令入口和文档链接时可直接运行

```bash
python3 -m unittest discover -s src/navlab_bringup/test -p test_workspace.py
```
