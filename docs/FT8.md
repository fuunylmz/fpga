# EBAZ4205 WebSDR · FT8 接收台

接收机共用一套调谐设置。点击 FT8 打开面板不会主动切台，选频段再点「接收 USB」会切到 USB 3.3 kHz。完整时隙为 15 秒，调谐后首条结果可能要等近 30 秒。仅接收，关闭面板或网页声音后仍对 USB 信号解码。

V4.5 默认使用「弱信号」。板卡负载较高时可以切换到「标准」。此设置由接收机共享，在下一次提交解码任务时生效。状态栏依次显示实际尝试数、候选池数量和补解成功数。[算法与测试](V45.md)。

实时页最多 150 条，日志自动保存在板卡同目录 reception.sqlite3，最多 5000 条。仅记录通过解码校验的报文。清屏仅隐藏本页实时记录，日志保留。CSV 导出当前筛选结果。旧记录没有 SNR 或 DT 时显示横线。关注和本站网格按浏览器保存。输入 4 或 6 位 Maidenhead 网格后按回车保存，按网格中心计算大圆距离和初始方位。点击同频报文在频谱标出音频位置，异频需要点「切台定位」。

地区由常规 FT8 发射方呼号前缀推断，并非实际位置认证。特殊呼号、移动台、自由文本及未解析的哈希呼号可能识别不准。地图仅使用报文网格，包括带 * 的同呼号近期网格。地图连线仅表示端点关系。SNR 为解码音调轨迹功率减去邻频噪声估计，归一化至 2500 Hz，受衰落、邻台及滤波影响。DT 估计相对标准起始的差值，受板时钟及处理延迟影响。

依赖原 PYNQ 运行环境。将同一次构建的 bit/hwh 与 web 目录的 websdr.py、radio.py 放在一起。进入该目录执行 sh decoder/build.sh 和 gcc -O3 -ffast-math -fPIC -shared iq_reader.c -pthread -lm -o libiq.so，确保 ft8rx 可执行。不得与正在占用 FPGA 的另一服务同时启动。归档不含用户接收日志。

解码库 https://github.com/kgoba/ft8_lib 提交 9fec6ca39886edbf96f4f5e71edc76da5074e871，许可见 decoder/LICENSE 和 decoder/KISS-LICENSE。前缀依据 https://www.itu.int/gladapp/Allocation/CallSigns 。地图源自 Natural Earth 1:110m Land，https://www.naturalearthdata.com/ 。前缀和地图均已内嵌，无在线地图请求。
