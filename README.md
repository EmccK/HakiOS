# HakiOS for Xiaomi 17 Pro

[![License: MITNC-1.0](https://img.shields.io/badge/License-MITNC--1.0-red.svg)](LICENSE)

在小米 17 Pro（代号 pandora，骁龙 8 Elite Gen 5 / SM8850，Adreno 840）上启动 iOS 27.2（24B119，iPhone 17 Pro 用户态）。

底层用的是 [HakiOS](https://github.com/oosexgang/hakios-xnu-kernel)，也就是基于 Apple xnu-12377.121.6 的内核和启动 loader。这个仓库在 HakiOS 之上补了这台手机需要的驱动、UEFI、GPU 的 Metal 插件，以及从 Android 一键切到 iOS 的 App。iOS 本身的系统文件不在这里，需要用自己下载的官方 IPSW 生成。

> 这是研究项目。写分区操作不当可能让手机变砖，后果自负。

## 现在能用的

| 功能 | 状态 |
| --- | --- |
| CPU | 7 核全开，SCMI 按负载调频，热了再压上限 |
| GPU | Adreno 840 硬件加速，Metal 可用，系统界面全部由 GPU 合成（含 Liquid Glass 毛玻璃效果）；按负载在 160～1200 MHz 之间调频 |
| 屏幕 | 120 Hz；iOS 按 1206×2622 绘制，显示控制器直接读 GPU 画好的画面并缩放到屏幕，不撕裂 |
| 触摸 / 按键 / 背光 | 可用 |
| 电池 | 真实电量和温度（BQ27z561） |
| Wi-Fi | WCN7860，可连网，开机后会自己连上认识的网络 |
| 扬声器 | ADSP 加 CS35L43 功放，可以出声 |
| 存储 | 内核自己驱动 UFS 4.0 控制器读写，不经过 loader；iOS 系统卷只读，`/private/var` 可读写，重启后数据还在 |
| 双系统切换 | Android 里点 App 进 iOS；iOS 里关机或到时间后自动回 Android |

## 还不行的

- 相机、蜂窝网络、蓝牙、传感器、震动都没做；麦克风没验证。
- 从 Android 切到 iOS，偶尔会一直停在苹果 logo：系统其实在跑，只是锁屏没画出来，到时间会自己回 Android。原因还没查。
- Wi-Fi 开机后要十几秒才出来（射频冷校准就要 8 秒多）；设置里的 Wi-Fi 列表和输密码框出来得慢。
- App Store 最多只能浏览，不能下载安装：解密 App 要 FairPlay，需要手机里没有的安全芯片（SEP）。
- 桌面上的天气、照片小组件以前一直是灰色占位（系统没有启动它们的扩展进程），Wi-Fi 修好之后还没重新核对。
- 没有定位：这台手机的 GPS 在基带里，内核还没有在这台手机上启动基带。gpsd 由一个替身顶着，locationd 不会空转。

## 目录

| 目录 | 内容 |
| --- | --- |
| `hakios-xnu-kernel/` | HakiOS 内核树（上游 `e0a081ab`）加上本移植的全部改动：pandora 设备包、驱动、loader、Metal 插件、相机库、单元测试 |
| `uefi/` | Mu-Silicium 的 pandora 平台包，以及对 Mu-Silicium 的补丁（文本补丁加驱动字节补丁） |
| `mesa/` | Metal 插件用到的 Mesa 着色器编译库（libannibaleair）：针对 Mesa 26.2.5 的补丁 |
| `android/SwitchToIOS/` | Android 端的「切换 iOS」App |
| `tools/` | 打启动包、打双启镜像的脚本 |
| `docs/` | 中文文档 |

## 需要自己准备的

以下内容有版权，或者跟每台手机绑定，所以都不在仓库里：

- **iOS 27.2 的 IPSW**：从苹果官方下载，用来生成系统镜像和小系统盘。
- **手机自己的固件**：GPU、Wi-Fi、音频 DSP 的固件文件，从自己手机的 Android 分区里取。
- **手机的设备树**：从 `/sys/firmware/fdt` 读出来，UEFI 编译时要用。
- **原厂 PmicDxe 驱动**：从自己手机的 `uefi_b` 分区里解出来。
- **darwin 分区**：要在手机存储上自己建一个分区来放 iOS，分区的 GUID 和位置写在 `hakios-xnu-kernel/arch/arm64/boot/dts/pandora/board.dts` 的 `storage {}` 里，换手机要改成自己的。

## 文档

- [移植说明](docs/移植说明.md)：启动流程、分区布局、编译和部署步骤、启动参数
- [来源与许可](来源与许可.md)：每部分代码从哪来、用什么许可证

## 致谢

HakiOS（oosexgang）、hackios-xnu-kernel / hackios-xnu-userland（iola1999、OOSEX GANG）、UniXNU / UniXNU-pudding、data-a-live、Project Silicium（Mu-Silicium）、myron-uefi、Mesa / freedreno，以及 Linux 内核里 Qualcomm 相关驱动的作者。
