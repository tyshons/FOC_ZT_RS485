# 双轴转台 Phase 2 验收交付

这是 turntable-phase2 的配套快照，开发机仅完成离线回归。请现场验收 AI 阅读 Controller/docs 下的文档，先执行 Phase 1，再执行本阶段增量项。遵守现场授权范围和操作规程。未验证俯仰机械支撑、断能行为和电流电压比例前只做逻辑级验证，禁止自行驱动设备。

- 三板固件位于 Controller/firmware，源码和主机测试位于 Controller，配套上位机源码位于 GUI。请勿搭配旧版 exe。
- 先在解压根目录执行 python verify.py 检查文件，再在 GUI 目录使用安装了 requirements.txt 依赖的环境运行 python -B turntable_control.py。
- 将 Controller/docs 对应矩阵中的所有结果、原始日志和波形按编号返回。不要将模拟结果填写成实测。
- MANIFEST.json 记录了两个 Git 提交和各文件的 SHA256。禁止混用两个阶段的固件和 GUI。
