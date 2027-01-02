# 目录与命名约定

[文档首页](README.md) · [实验入口](../experiments/README.md) · [报告索引](reports/README.md)

工程文件和目录用小写英文，单词之间用下划线。BuildingFull 新录包按 `building_full_<路线>_<安装>_<高度>_<行程>_<IMU>` 命名，例如 `building_full_north_inverted_h50cm_ascent_noisy`。名称描述实际采集配置，不能用来切换航线或安装角。复录可加 `_repeat` 等后缀，使用未占用的目录。

[录包预设](recording.md)沿用历史规范名，0.70 m 组省略高度，0.50 m 组保留 `h50cm`。同名时自动追加 `_repeat_<时间戳>`。旧报告和脚本文件名保留原编号及前导零。`04` 对应 `building_full_south_upright_ascent_noisy`，旧名 `building_full_04`。`2f` 表示二楼。详见[录包名、菜单和脚本参数对照](reports/forward_lidar/README.md#录包命名)。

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

## 命令行翻译

[根脚本](../navlab.sh)在宿主机选择语言并传入容器。菜单和命令行的英文消息通过 [tr](../src/navlab_mapping/navlab_mapping/i18n.py) 查找[中文译文](../src/navlab_mapping/navlab_mapping/zh.po)。把变量放入占位符，先翻译再调用 `.format(...)`。命令名、参数、文件标识和实验字段保持原样。

更新译文后在仓库根目录用 Babel 重新编译并同步提交 `zh.po` 和 `zh.mo`。运行脚本只需要 Python 标准库提供的 gettext，维护译文时才需要 Babel。

```bash
pybabel compile -l zh -i src/navlab_mapping/navlab_mapping/zh.po -o src/navlab_mapping/navlab_mapping/zh.mo
python3 -m unittest discover -s src/navlab_bringup/test -p test_cli_language.py
```
