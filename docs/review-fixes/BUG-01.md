# BUG-01：NFC 异步接收队列

状态：已修复，主机回归通过；KMDF 构建及真机验证待执行。

审查基线为 955d87ff53fe2ebf9d71b0e0f92c1c18efcd7cf5。本 PR 只修改 NFC 驱动和其测试，其他审查问题由独立 PR 处理。

## 实际修改

- 将手动接收队列移到控制设备，与接收 IOCTL 的默认队列属于同一 WDFDEVICE；取消回调通过控制设备上下文找到父设备。
- 过滤 ST 诊断通知后使用 WdfRequestRequeue，重新排队前增加待处理计数，失败时回滚，覆盖重新排队时立即取消的情况。
- 使用 io_lock 串行化运行状态检查、入队、重新入队和会话清理，避免停止会话时漏掉刚重新排队的请求。进入 D0 前和退出 D0 后拒绝新读取及启动会话。
- 控制设备销毁前停止并等待轮询线程，再同步清理默认队列、手动队列及取消回调；删除后清空保存的队列句柄。

## 已执行验证

- 以 GCC C17、-Wall -Wextra -Werror 编译 core.c、compat.c 和 tests/nfc_test.c，运行输出 nfc passed。
- 运行 python src/dada-nfc/tests/km_queue_test.py，通过生产队列处理函数和真实 NFC core 的主机模型，覆盖无数据挂起、正常交付、过滤通知后等待、入队/重新入队时立即取消、转发/重新入队失败、停止与入队/重新入队交错、会话停止、D0 退出及控制设备删除；全部通过。
- git diff --check 通过。

主机模型显式检查 WDF 的设备归属及同队列转发约束，并检查计数不为负、请求只完成一次；它不模拟全部 WDF 内部行为和任意线程调度。

## 待验证

本机主仓库已改用 tools/dada-cli，原 tools/test-dada-nfc.py 不存在。已安装的 Windows Kits 缺少 wdf.h，尚未执行完整 KMDF/UMDF 构建、Driver Verifier、ARM64 设备上的 NCI 握手、连续收包、取消、休眠恢复和设备移除测试。
