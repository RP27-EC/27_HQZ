# 妙板 CLion 配置状态

芯片为 STM32H723VGTx。该工程当前只有 `MDK-ARM/DM-MC02.uvprojx`，没有 CMake 构建入口。

目标方案是 **CMake + ARM GCC → ELF → J-Link / DAPLink 烧录和调试**。此前生成的 Keil 构建包装不符合这个目标，已停用；不能把四个配置入口存在当作 GCC 迁移完成。

当前配套脚本会因缺少 CMake 或旧状态而停止，不调用 Keil，也不连接下载器。

迁移还需处理 GCC 启动文件、GNU 链接脚本、实际源文件/宏/头文件路径、FreeRTOS 移植层、库和内存段。未进行迁移、编译、烧录或实机验证；原 Keil 工程保持不变。

公共模板和已适配的点灯工程分别位于：

- `G:\STM32_ALL\RM\Clion_somethings\MiaoBoard`
- `G:\STM32_ALL\RM_code\damiao\LED_Blink_cmake_jlink`
