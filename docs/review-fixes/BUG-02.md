# BUG-02：Modem transport 生命周期并发保护

状态：已修复；主机回归通过；完整 KMDF/ARM64 构建与真机验证待执行。

## 修改

- 在 DriverEntry、任何 WDF 入口可达之前初始化独立于 gModem 的生命周期互斥锁、访问自旋锁和用户排空事件。
- 启动、启动失败回滚和停止都在同一生命周期互斥锁下执行，明确区分 STOPPED、STARTING、RUNNING 和 STOPPING；失败回滚使用持锁内部函数，不递归获取互斥锁。
- D0Exit/Cleanup 关闭新的启动入口；D0Entry 重新允许惰性启动。因此排队中的 BOOT 或 IPA_START 不能在停机后重新创建 transport。
- 每个公开的收发、快照、SMEM 查询、显示状态和唤醒入口都通过访问计数持有本轮资源。停止先拒绝新用户，唤醒现有接收者，再等待所有用户与唯一工作线程退出后释放映射和缓冲区。
- 接收事件使用 NotificationEvent，和 RxLock 配合清除空队列通知；停止也在 RxLock 下置位，保证并发的多个等待者全部被唤醒，并避免清掉停机通知。
- 工作线程和电源回调不获取生命周期互斥锁，避免停止等待它们时形成锁循环。启动使用内核线程句柄并检查线程对象引用结果；引用失败时先通过句柄等待线程退出，再回滚。

## 已执行验证

Windows MinGW GCC，C17，编译实际 transport.c 的主机生命周期测试通过：

~~~powershell
gcc -std=c17 -O1 -g -Wall -Wextra -Werror -Wno-multichar -Wno-unknown-pragmas -I src/dada-modem/tests/transport_shim src/dada-modem/tests/transport_lifecycle_test.c -o "$env:TEMP/dada_modem_transport_test.exe"
& "$env:TEMP/dada_modem_transport_test.exe"
~~~

覆盖并发启动只创建一个线程、启动/停止重叠、5 个池分配点与 3 个映射点失败、线程创建/引用失败、失败后重试、正常 AT/QRTR 接收与超时、正在发送/读取快照时停机不提前释放资源，以及 9 个跨三类接收队列的等待者在停机时全部退出。内核 API 由使用 Windows 同步原语的主机 shim 代替；这不等同于 KMDF 或硬件故障注入。

使用主仓库 tools/dada-cli/src/drivers.rs 中 modem 主机测试的源文件集合，以 GCC -std=c17 -O1 -g -Wall -Wextra 编译并运行既有 dada_modem_test.c，全部通过。GCC 报告两处既有定长字符串初始化警告（该文件未修改）。

git diff --check 通过。

## 待验证

- 本机 Windows SDK 缺少 km/ntddk.h 与 WDF 头文件，未进行完整 KMDF/ARM64 编译；主仓库的测试运行器指定 clang-18 和 ASan/UBSan，本次使用可用的 Windows GCC，未运行消毒器。
- 测试替代了 IPA 唤醒入口，只验证由 BOOT 与 IPA_START 共用的 transport 生命周期；既有 IPA 自身启动/停止状态机不在本修复范围。
- 真机并发 BOOT/BOOT、BOOT/IPA_START、休眠/恢复与移除期间收发，驱动验证器、资源泄漏检查和真实内核故障注入均待执行。
