# MotionScribe 双模式触屏 UI

手写页右上角并排显示 START 和 RESET。按 RESET 清空画布和已记录的笔画，可立即重新书写，再按 START 发送新笔迹。各预设页右上角仅显示 START。Content Selection 分类页显示分类入口。

按钮模式选择图案时只在本地预览。按 START 后，树莓派通过 I²C 发送 SELECT_FLASH（0x07），载荷是一个字节的预设 ID。表情、课程、大学共用这个流程。

进入手写模式即可书写。按 START 后保留画面，树莓派通过 0x04、0x05、0x06 上传笔画坐标。每个点包含 X、Y 和笔画编号。两种模式均保留 PING 同步、状态查询、响应和 CRC 检查。普通任务完成后确认结果。预设任务返回捕获状态 6、motion=0、done=0、frames=0 时保留结果供 ST-LINK 导出。

在树莓派上，等待当前传输结束并退出旧 UI，在解压目录运行 bash install_autostart.sh。安装器将原文件备份至 ~/raspberry_test/backups。运行 bash ~/raspberry_test/start_motionscribe.sh 启动。I²C 使用总线 1、7 位地址 0x42，传输日志位于 ~/raspberry_test/point_transfer_logs。
