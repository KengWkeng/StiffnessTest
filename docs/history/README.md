# 历史配置与过期材料（不要用于当前运行）

本目录只存放已过期、会与现行 EtherCAT 方案矛盾的材料，避免阅读或误加载。

- `AllDevice.json`、`config.json`：旧 Modbus 电机 + 力传感器方案。现行程序会拒绝加载。
- `config.ethercat.json`、`config.ethercat.hardware-pending.json`：过期草稿（含不正确的 IO 别名等），不要用于连接。
- `ethercat-csp.md`：首版构建说明，路径和 Qt 版本已过时，以 `docs/HOST_TEST.md` 为准。

源码树中已删除旧的 `ModbusMotor` / `ModbusLoadCell`。本机另有项目外备份，不随本仓库分发，也不要当作现行代码阅读。

当前唯一推荐入口：`scripts/run-stiffness.sh`，配置见仓库根目录的 `config/` 与 `README.md`。`docs/history/` 下的 JSON 与 `ethercat-csp.md` 都已过期。
