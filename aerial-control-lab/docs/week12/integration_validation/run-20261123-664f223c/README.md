# Week12 集中回归实际结果

实际日期：2026-11-23（Asia/Shanghai）。本轮用户明确委托 Codex 完成 CMake 登记、配置、构建和 CTest；此前本人/插件的定向执行归属保持原记录。

- 预设：windows-mingw-gcc-debug。
- 配置、完整构建、完整 CTest 的退出码均为 0。
- 集中 CTest：190/190 通过，失败 0，总实际耗时 68.76 s，仅完整执行一次。
- 新增唯一串级测试 quadrotor_cascade_demo.validation：通过，60.36 s；16 个工况及一条抗饱和比较全部 PASS。
- 既有九组共同向量实际跨语言 PASS 另见原始 JSON 与周报，未借本次 CTest 重算或改写其执行来源。
- 配置中 Eigen 的 CMP0146 提示为弃用警告，配置退出码 0；本轮未修改依赖或压制该警告。

记录文件：

- [配置输出](configure.log)
- [构建输出](build.log)
- [完整 CTest 输出](ctest.log)
- [CTest 原生日志](LastTest.log)
- [串级演示实际标准输出](cascade_validation.stdout.txt)
- [选取的实际场景指标](selected_cascade_metrics.json)
- [执行信息和文件哈希](integration_result.json)

原生 LastTest.log 的 Windows CP936 编码与字节原样保留；串级标准输出已解码提取为 UTF-8。上轮 CTest 日志存于 previous_ctest_logs，构建目录未清理。CTest 原有 CSV 测试随本次完整回归执行；本轮未额外登记 CSV 测试或新增绘图。

结论限于当前固定教学参数、注册测试和规定仿真工况，保留原 I/H/G 来源，不代表独立掌握全部控制理论或完成实飞验证。
