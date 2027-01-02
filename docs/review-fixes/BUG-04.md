# BUG-04：GLINK 失联时保留本地充电泵关闭动作

状态：已修复；主机回归通过，驱动构建及真机故障注入待完成。

审查基线：`955d87ff53fe2ebf9d71b0e0f92c1c18efcd7cf5`。

## 修改

- 本地准备/启用 SC8585 前记录可能已触达硬件的状态。远端 ready/sync 丢失或快充策略要求停泵时，保留独立的待关闭状态；本地 I²C 停泵不再依赖 GLINK ready/sync。
- 关闭失败后，即使软件策略已进入 IDLE，后续轮询仍重试；期间不喂狗、不重新准备或开启 CP，并维持 Buck 的 CP 安全限流意图。关闭状态在 D0 周期间保留。
- 线程退出对本地停泵做有限重试，D0Exit 在释放 I²C 映射前补充重试；路径仅使用本地 I²C 和原有硬件锁，不增加休眠期间的 GLINK 调用。
- `DpSc8585EnableCharge(FALSE)` 只有在 CHG_EN/QB_EN 清零写入成功且读回确认后才解除硬件看门狗及连续 ADC。清零或确认失败时保留原有约 5 秒硬件看门狗作为后备保护。启用前若看门狗配置失败，拒绝开启 CP。

## 已执行验证

- `python src/dada-power/tests/cp_shutdown_test.py`：通过。以 GCC C17、`-Wall -Wextra -Werror` 编译真实 `sc8585.c`、`fastchg.c` 和从生产 `driver.c` 提取的本地关闭、ready/sync、策略门控及关闭动作代码，注入 I²C 寄存器读写和锁桩。
- 覆盖 CP ACTIVE/PREPARE 下 ready=false、sync 丢失、I²C 关闭失败后进入 IDLE、ready 立即恢复、持续失败后恢复、看门狗解除失败重试、IDLE 时退出、退出重试耗尽、映射释放/恢复，以及关闭读回失败或位仍置位时保留看门狗。断言检查实际模拟寄存器、锁覆盖及看门狗/ADC 写入顺序，未仅检查软件状态。
- 用同一桩测试替换为基线 `sc8585.c`：按预期在「CHG_EN 关闭失败后仍写看门狗/ADC」断言失败，验证新增检查能捕获原先的后备保护缺陷。
- 原有 `tests/test_fastchg.c`、`tests/test_buck_policy.c` 以 GCC C17、`-Wall -Wextra -Werror` 编译执行：均通过。以上主机测试未开启 ASan/UBSan。
- `git diff --check`：通过。

## 待验证

当前主机的 VS18 无 `WindowsKernelModeDriver10.0` 平台工具集，同批 GPU 的 MSBuild 验证报 `MSB8020`；未完成 ARM64 电源驱动构建。需补齐工具链后编译，并在真机运行期间注入 ready/sync 失联、I²C 关闭错误、休眠恢复及卸载，通过寄存器/遥测确认及时停泵。有限重试全部失败时不会宣称硬件已关闭；待关闭状态和硬件看门狗后备保护仍保留。

与 BUG-03 的兼容点：`BuckFastChgActive` 在待关闭期间保持置位，可供无线共享属性仲裁继续尊重 CP 的控制权。两个修复不互相依赖新增符号。
