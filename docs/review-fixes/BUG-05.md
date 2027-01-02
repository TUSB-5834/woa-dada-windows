# BUG-05：GPU 批量创建失败状态

状态：已修复；主机回归通过，驱动构建及真机验证待完成。

审查基线：`955d87ff53fe2ebf9d71b0e0f92c1c18efcd7cf5`。

## 修改

`src/qcom-gpu/wddm/memory.c` 中实际注册的 `A830CreateAllocation` 在每个分配开始时重置校验失败状态。前一个 OWNED 分配的 `A830SharedCreate` 成功码不会再流入后续无效项的返回值。实际池分配失败和共享缓冲区创建失败仍返回各自的错误码。已有的逐项回滚与本次新建资源句柄清理保持生效，调用方已有的资源句柄不被释放。

## 已执行验证

- `python src/qcom-gpu/tests/create_allocation_test.py`：通过。测试从生产 `memory.c` 提取 Create/Destroy 回调，使用带泄漏与重复释放断言的主机桩，以 GCC C17、`-Wall -Wextra -Werror` 编译执行。
- 覆盖先成功创建 OWNED 分配，随后版本、私有数据大小/空指针、尺寸、标志、旋转、格式、宽高或 pitch 校验失败；混合分配回滚；各项池分配及共享创建失败；原有资源句柄；完整成功的混合批次和空批次。
- 同一测试针对基线 `memory.c` 执行：在首个「第一项成功、第二项版本错误」用例按预期失败，证明能复现原问题。
- `git diff --check`：通过。
- 尝试 `MSBuild src/qcom-gpu/wddm/qcom_gpu.vcxproj /t:ClCompile /p:Configuration=Release /p:Platform=ARM64`：环境缺少 `WindowsKernelModeDriver10.0` 平台工具集，报 `MSB8020`，未完成驱动编译。

主仓库已将旧 `tools/check_qcdxkm8750.py` 替换为 Rust `tools/dada-cli/src/checks.rs`；该入口检查旁边的 `qcdx_*` ABI/静态约束，未覆盖本次 A830 回调。当前环境没有 Cargo/clang-18，未运行此入口。

## 待验证

安装匹配的 WDK 平台工具集后完成 ARM64 驱动构建，并在 DXGK/真机环境重复批量分配、故障注入和释放测试。主机桩验证返回状态与回调所有权清理，不模拟真实 GPU 映射或内核执行。
