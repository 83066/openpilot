# BLE 变道条件开关与可读性

源码基线：publish/dev-sp-npu-20261115，3aa69910f82。仅修改源码，未部署。

在设置 → 转向 → 变道设置提供五组开关：0x247 可用状态；0x247 请求20/21；0x399 侧方11/12；前方13/14；碰撞时间22/24。每组覆盖左右，默认开启，参数持久保存，card 约1秒刷新。关闭障碍项同时影响启动许可和启动后的该项障碍复查；BSM、路沿及其余条件不变。关闭后命中原因仍通过 carStateSP 发布到日志/UI，标记“已跳过”；独立发布实际生效的关闭项目清单，避免 UI 只读参数造成时序误判。

新增 schema 字段采用追加 ordinal，不更改旧字段。安装需要重建参数库、schema 相关原生目标并按正常 manager 流程初始化新参数，不能只替换 Python 文件。

屏幕用固定48号字、左右分栏、自动换行替代最长行缩字。标题说明不包含所有变道条件。预览使用生产布局/换行函数、项目简体字体及 UI FONT_SCALE，通过 Pillow 接收绘图调用；这是宿主布局检查，不是 C3 截图。发现子集字体缺少“忽略”“代表”和全角斜杠，采用“已跳过”、简化标题和 ASCII 斜杠。

验证：新测试先失败，再实现。11项 pytest 通过，覆盖8个左右障碍原因的开/关/重新开启、独立可用性阻止保留、已跳过原因/关闭项目输出、字体不缩小、真实设置按钮 → Params → card 链路，以及原有可用性/报文解码/过期/来源/变道状态机/设置测试。已有三个工作区测试包含此前暂停的“删除条件6”候选，未改动或提交；基线回归从 HEAD 导出至 /tmp/test_ble_baseline_{permission,obstacles,settings}.py 执行。

命令（PYTHONPATH 先包含此工作区及 opendbc_repo）：

```
python -m pytest openpilot/selfdrive/ui/tests/test_ble_gate_switches.py /tmp/test_ble_baseline_permission.py /tmp/test_ble_baseline_obstacles.py /tmp/test_ble_baseline_settings.py -q -o addopts=
```

证据：/Users/mile/Desktop/mo-op/artifacts/ble-gate-buttons-20261116/preview.png 和 render_preview.py。

限制：未执行设备原生完整构建、安装、真实 NPU 或道路验证。按钮会实际关闭对应阻止，不是只隐藏文案；道路上关闭障碍保护存在风险，设置页提示停车操作。历史失败无日志，不能据此宣称已修复变道失败根因。
