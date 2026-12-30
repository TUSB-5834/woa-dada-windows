# 驱动仓库开发规范

1. **统一分支**：所有小米 15 (`dada`) 驱动开发与修复均在 `main` 分支进行，并与主仓库 `xiaomi15-woa` 及 UEFI 仓库 `uefi-dada-sm8750-woa` 保持一致。
2. **构建与验证**：构建、签名与主机 ASan/UBSan 测试工具统一位于主仓库 `tools/`。提交驱动改动前，请运行对应模块的 `tools/test-dada-*.py`（GPU 改动请运行 `tools/check_qcdxkm8750.py`）并确认 `git diff --check` 无告警。
3. **禁止提交私有文件**：原厂固件、单机校准 JSON、设备日志、构建产物与签名私钥仅保存在本地被忽略目录。
4. **提交与推送顺序**：先在本仓库提交并推送，再到主仓库更新 `sources/woa-dada` 子模块指针。
