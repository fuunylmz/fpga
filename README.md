# EBAZ4205 WebSDR V4.5

基于 Zynq-7010 和 AD9226 的中短波直采接收机。FPGA 完成采样、数字下变频和抽取，板上 ARM 提供浏览器频谱、瀑布图、音频与 FT8 接收解码。仅接收。

| 部分 | 配置 |
| --- | --- |
| 硬件 | EBAZ4205、黑色扩展板 P5、单通道 12 位 AD9226 |
| FPGA | XC7Z010-CLG400-1，Vivado 2026.2 |
| 全景 | 标称 64 MSPS，0–32 MHz，32768 点快照 |
| 连续收听 | 32 位 NCO、六级 CIC /512、23 抽头 FIR /2，16 位 I 和 Q 各 62.5 kSPS |
| 独立频谱 | 单独的 DDC 与 DMA，缩放时不占用音频通道 |
| WebSDR | AM、USB、LSB、CW、NFM，频率校准、带宽调节、FT8 日志与地图 |

V4.5 调整 FPGA 自动增益回升条件，增加短时读数保持和 FT8 弱信号模式。请重新构建配套位流并重编解码器。[变更与测试](docs/V45.md)。

V4.4 增加增益补偿电平、带内噪声与 SNR 估算、音频降噪和自动陷波。[操作说明与测量限制](docs/V44.md)。

## Windows 编译

1. 安装 [Vivado 2026.2](https://www.amd.com/en/support/downloads/adaptive-socs-and-fpgas/development-tools/2026-2.html)，选择 **SoCs → Zynq-7000**，为本机配置 Basic 或其他有效许可。
2. 用 Git 克隆，或下载 ZIP 并完整解压到短英文路径，如 `D:\EBAZ`。
3. 双击根目录的 **build.cmd**。如果没找到工具，按提示指定 `vivado.bat`。也可从 CMD 执行以下命令。

```bat
cd /d D:\EBAZ
build.cmd "F:\AMD\2026.2\Vivado\bin\vivado.bat"
```

每次构建使用新的工作目录。成功后打开其中的 `out`，检查 `SUCCESS.txt` 和时序、布线、CDC、DRC 报告。生成的工程在 `proj/ebaz_sdr_ddc.xpr`，后续修改请编辑仓库的 [src](src)，避免重新构建时丢失改动。见 [Windows 说明](docs/Windows.txt)。

## Linux 编译

在已配置 Vivado 2026.2 的 Bash 终端执行 `bash build.sh`。也可以设置 `VIVADO_SETTINGS` 指向本机的 `settings64.sh`。输出位于新建的 `build.*/out/`。两个平台共用 [建工程脚本](src/build_ddc.tcl)，脚本自动生成顶层 wrapper，并在布线后检查点上完成附加约束、物理优化和时序检查。

## 在板上运行

请先核对 [引脚与时序约束](src/ebaz4205.xdc)，尤其是扩展板版本和时钟。需已有支持本板的 Linux / PYNQ 环境、Python 3、NumPy、GCC 和板载网络。仓库不含系统镜像、Vivado 许可或预编译位流。

1. 将 [web](web) 目录完整复制到板卡独立目录，把**同一次构建**的 `ad9226_v45.bit` 和 `ad9226_v45.hwh` 放到 `websdr.py` 旁。
2. 在板卡该目录编译本机库和解码器。

```sh
sh decoder/build.sh
gcc -O3 -ffast-math -fPIC -shared iq_reader.c -pthread -lm -o libiq.so
```

3. 确认没有其他进程占用 FPGA，保留旧版与串口恢复手段。**启动服务会加载位流，网口经过 FPGA，远程连接可能中断。** 用已配置 PYNQ 且有硬件访问权限的环境执行 `python3 -u websdr.py`。
4. 在可信局域网打开 `http://板卡IP:8080/`。服务没有用户认证，多位使用者共享接收设置。时钟 ppm 按各自板卡校准，默认为 0。FT8 需准确系统时间，参见 [FT8 使用说明](docs/FT8.md)。

## 验证与限制

在仓库根目录，安装 Icarus Verilog、Python 3.9+ 和 NumPy 后执行 `bash tests/run.sh`。另装 Node.js 后可执行 `python3 tests/backend.py`，离线检查模拟 DMA、采样率校准和网页脚本语法。

V4.3 新增前馈自动增益、插值消隐、接收使能握手和分阶段削波统计。见 [V4.3 使用与验收](docs/V43.md)、 [V4.2 操作与验收](docs/V42.md)、[V4.1 FIR](docs/V41.md) 和 [V4.0 诊断接口](docs/V4.md)。请勿混用不同构建的位流、HWH 和软件。

## 参考与许可

- 接收架构参考 [guido57/EBAZ4205_SDR_spectrum](https://github.com/guido57/EBAZ4205_SDR_spectrum)。
- FT8 接收使用 [ft8_lib](https://github.com/kgoba/ft8_lib/tree/9fec6ca39886edbf96f4f5e71edc76da5074e871) 和 Kiss FFT，保留 [MIT 许可](web/decoder/LICENSE) 与 [Kiss FFT 许可](web/decoder/KISS-LICENSE)。
- 地图使用 [Natural Earth](https://www.naturalearthdata.com/) 数据，呼号前缀参考 [ITU](https://www.itu.int/gladapp/Allocation/CallSigns)。
