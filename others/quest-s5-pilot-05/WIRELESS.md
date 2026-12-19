# Quest 双 S5 试操｜USB 与 Wi-Fi

**首选先用 USB 验证同一段操作，再切 Wi-Fi。** 两者均在头显打开 `http://127.0.0.1:8717/`，以 ADB 反向转发访问电脑仿真。服务仅监听电脑回环地址，不需要把端口开放给局域网。无线链路须由你在已授权的设备上启用。脚本只读取 ADB 已知设备列表，按给定串号选中设备，不探测网段、不自动配对、不启用 TCP 调试。无线操作尚需在现场验证。

## 先用 USB

从解压目录启动。先确认电脑能运行包内的 Python 仿真，头显已开启开发者模式。用数据线连接，在头显内允许调试。Windows 双击 `quest_s5_lab/usb.cmd`，或运行下面的命令。

```text
python -B -m quest_s5_lab.connect_usb
```

默认等候已授权的 USB Quest 最长 4 分钟。只有一个可用 USB 头显时才自动选择，多个设备请用下方的 `--serial`。脚本尝试为首次使用者打开页面，若未打开请在 Quest 浏览器输入上面的本地地址。具体转发机制见 [Meta 浏览器本地调试说明](https://developers.meta.com/vr/documentation/web/browser-remote-debugging/)。

- **请保留首次启动服务的命令窗口。** 新服务默认运行 180 分钟，按 Ctrl+C 可停止。需要改时长时，首次运行时加 `--minutes 60` 即可。再次启动会复用已有服务，原定时不延长。
- **摘下头显再回来**，先松开双手 Grip，重新拾取手柄。按页面提示长按退出操作后，回到原标签页选模式即可再次进入。退出 XR 会话后，电脑服务保持运行。
- **断开后重连**，重新执行原启动命令修复转发。若已打开过页面，默认不再弹出新页。刷新原标签即可。加 `--open` 可再次请求打开页面，`--no-open` 只配置转发。
- **版本或端口冲突**，旧服务的状态页缺少 `version = pilot-5`、端口上运行的是其他程序，或头显的端口已转发到别处时，启动脚本会停止，不替换冲突服务或映射。核实冲突来源后，关闭自己的旧服务再试。

## 用无线 ADB

1. 让头显和电脑接入同一可信 Wi-Fi。在 Meta VR Developer Hub（MVDH）的 Device Manager 页面选择这台已授权头显，在 Device Actions 中启用 **ADB over Wi-Fi**，待显示已启用后再拔掉数据线。首次使用可能仍需 USB 完成设置。见 [Meta 设备管理说明](https://developers.meta.com/vr/documentation/native/android/ts-mqdh-basic-usage/) 和 [Meta 浏览器无线调试说明](https://developers.meta.com/vr/documentation/web/browser-mqdh/)。
2. 运行下方第一条命令。复制输出中自己这台在线 Quest 的第一列完整串号，替换第二条命令的示例值。串号可能是 IP 与端口，也可能是系统给出的设备服务名。**不要猜端口。** 设备未列出时请先检查 MVDH 中的连接状态。

```text
python -B -m quest_s5_lab.connect_usb --list
python -B -m quest_s5_lab.connect_usb --serial 192.0.2.9:4567
```

3. 如果 MVDH 显示已连但脚本没有列出设备，请核对 MVDH 的 Settings → General → ADB Location。为上述两条命令都加上 `--adb "完整的 adb 可执行文件路径"` 以使用同一个 ADB。Android 无线调试的配对和网络条件见 [Android 官方文档](https://developer.android.com/tools/adb)。Quest 的具体界面以 Meta 文档和当前设备为准。
4. 无线断开时先确认 MVDH 恢复连接，再查一次串号并重跑命令。测试完成后可在 MVDH 关闭本次开启的无线调试。

## 体验和性能怎么判断

在相同起点与视角下分别做一次前推、停顿、退回、松手。关注是否突然停顿、丢跟踪或重握后跳动。保留每种连接各一段带标记的记录，把启用的模式和连接方式写在备注中。出现明显问题时先用 USB 重复同一动作，便于区分链路和运动映射问题。

完整仿真由头显本地渲染，传递手柄输入和机器人状态。三路相机另传一张拼接 JPEG，每路 384 × 216 像素。融合视图每帧最多增加 3500 个点，约 56 kB。初始搬箱仿真假设下拍到的单帧 JPEG 约 32 kB。画面上的毫秒数估算该帧从渲染到显示的时间，包含拉取请求的开销。开启短片时，前 20 秒还回传单眼压缩帧。做 USB 和无线对照时建议两次都关闭录像。二维对照还要连续回传电脑画面。无线网络抖动可能改变数据抵达间隔。记录中电脑端的采样间隔只能反映部分链路质量，不能据此宣称测得手柄到显示的总延迟。当前没有现场 Wi-Fi 速度或时延结果。

**不使用 ADB 的另一种设计**是局域网 HTTPS。Quest 浏览器为本地开发提供回环地址例外，普通局域网 HTTP 地址不能沿用该例外，见 [Meta WebXR 连接要求](https://developers.meta.com/vr/documentation/web/port-vr-xr/)。直连局域网需另配头显信任且匹配域名的 HTTPS 证书、访问控制和服务端来源校验。本包未启用该入口。
