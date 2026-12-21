# opc4 特斯拉默认配置

分支默认值保存在 [opc4_defaults.json](../../openpilot/sunnypilot/system/opc4_defaults.json)。普通 Git 推送不会读取 C4。想发布一套新设置时，在停车状态调好 C4 后，从 Mac 仓库根目录执行以下命令。

## 预览和导出

先预览。设备地址和密钥路径使用自己的 SSH 配置。

```bash
python3 -m openpilot.tools.export_tesla_defaults --device comma@comma.local --identity ~/.ssh/id_ed25519_github
```

确认档位和开关符合预期后，加上 `--write`，再检查差异。

```bash
python3 -m openpilot.tools.export_tesla_defaults --device comma@comma.local --identity ~/.ssh/id_ed25519_github --write
git diff -- openpilot/sunnypilot/system/opc4_defaults.json
```

设备使用已信任的 SSH 主机密钥。导出工具只读设备，不会提交、推送、安装或重启。也可用 `--data-dir /path/to/data` 代替 SSH 参数读取本地备份。备份缺失的字段会按代码内置值补齐，请先预览。提交上述 JSON 并发布分支后，新默认值才会分发。

## 生效规则

- 首次启动时，C4 管理进程在启动各服务前写入缺少的档位和开关。新机的混控转向采用大角 3。
- 已有设备首次迁移时，保留已有字段。旧版共存开关用文件是否存在表示，已有配置但缺少该文件时保留关闭状态。
- 升级时，未修改的项目跟随新默认值。通过 C4 或手机明确保存过的项目保持本机选择，即使后来选回了旧默认值。使用一键预设会记录该预设涉及的所有项目。
- 本机原有参数仍保存在 `/data/tesla_custom_config.json` 和独立开关文件中。上次默认值及个人选择标记保存在 `/data/opc4_tesla_choices/`。恢复设备备份时一起恢复这个目录。
- 如果配置校验失败，启动时跳过合并并记录异常。不要把设备的整个 `/data` 目录加入 Git。

范围为特斯拉定制页面的 9 个档位与 11 个开关。发布前尤其注意全控或混控、红绿灯辅助和共存开关的变化。车辆平台、MADS 激活权限、配对凭证、网络信息、日志上传和电池预热均不复制。
