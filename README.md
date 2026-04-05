# VSAT_Next

面向卫星 / VSAT / 非协作通信信号的 C++ 工程原型。当前重点不是只做目录或计划，而是持续把链路从“检测与识别”推进到“可分选、可同步、可解析出结构化结果”。

## 当前代码能力

当前主链已经覆盖：

1. `float32/int16` 交织 IQ 读取。
2. 载波检测、粗参数估计、调制特征提取、基础调制识别。
3. 目标级跟踪、协议候选、波形候选、解码计划。
4. 帧同步入口、首层字段解析、统一分选输出。

当前协议家族支持：

1. `GenericSatcom`
2. `DVBS / DVBS2 / DVBS2X`
3. `CCSDS`
4. `TTandC`
5. `BroadbandVSAT`
6. `OFDMBroadband`
7. `NavigationSpreadSpectrum`
8. `AnalogTransponder`

当前波形候选支持：

1. `OQPSK`
2. `pi/4-QPSK`
3. `GMSK`
4. `OFDM`

当前已接通的解析 / 同步入口：

1. `AIS_GMSK`
   当前可做前导同步和 AIS 头字段解析。
2. `COSPAS_SARSAT_Burst`
   当前可做突发入口和首层 burst fragment 提取。
3. `DVB_S2_BasebandFrame`
   当前可做 `BBHEADER` 搜索、CRC 校验和首层头字段解析。
4. `CCSDS_TransferFrame`
   当前可做 `ASM` 搜索和主头字段解析。
5. `TTandC_Burst`
   当前可做 burst sync 和通用头字段解析。
6. `OFDM_BroadbandGrid`
   当前可做循环前缀相关、provider-aware 网格入口和 frame-entry 字段输出。
7. `Navigation_SpreadAcquisition`
   当前可做 GNSS acquisition 入口，输出 `constellation / PRN family / search profile / doppler window / handoff readiness / acquisition grade`。
8. `Analog_NarrowbandMonitor`
   当前可做窄带模拟载波 / 音调监视入口和 monitor 字段输出。

当前信号目录已纳入 `31` 个条目，覆盖：

1. `GNSS`
2. `Iridium / Inmarsat / Thuraya / Globalstar`
3. `QO-100`
4. `AIS / Orbcomm / COSPAS-SARSAT`
5. `TT&C / CCSDS / DeepSpace`
6. `Ku Broadband VSAT / Inmarsat GX`
7. `OneWeb / Starlink / Kuiper / Telesat`
8. `C/Ku analog transponder`

当前 CLI 已输出：

1. `TARGET_PROTOCOL`
2. `TARGET_SIGNAL_MATCH`
3. `TARGET_WAVEFORM`
4. `TARGET_DECODE_PLAN`
5. `TARGET_FRAME_SYNC`
6. `TARGET_FRAME_FIELD`
7. `SORTED_TARGET`
8. `SORT_BUCKET_SUMMARY`
9. `SORT_GROUP_SUMMARY`

## 当前边界

当前工程已经不是“只有调制识别”，但也还没有做到“所有卫星信号全部完整解码”。

当前已做到的层级：

1. 公开标准中的一部分链路已进入真实帧同步和首层字段解析。
2. 部分私有体制已能稳定分选到 provider / family / decode-path。
3. `GNSS` 和 `LEO broadband` 已有真实入口字段，不再只是 catalog 命中。

当前尚未完成的关键项：

1. `DVB-S2/S2X` 的 `BBFRAME payload / FEC / TS/GSE` 深解析。
2. `CCSDS` 的 `APID / AOS / FEC` 深解析。
3. `GNSS` 的 `PRN / code-phase / Doppler` 捕获结果闭环与导航电文解析。
4. `LEO OFDM` 的 signaling / pilot / payload frame 结构推进。
5. 私有协议的完整 payload 解析插件体系。

## 构建与验证

构建：

```bat
scripts\build.bat
```

回归：

```bat
scripts\run_smoke_test.bat
```

CLI：

```bat
build\vsat_cli.exe
build\vsat_cli.exe --parity-report
build\vsat_cli.exe --iq-f32le path\to\capture.bin --sample-rate-hz 10000000 --center-frequency-hz 12000000000 --samples-per-symbol 4 --fft-size 1024 --frame-hop-samples 256
```

## 文档索引

当前保留并持续维护的文档如下：

1. [README.md](C:/Users/pc/Desktop/VSAT_Next/README.md)
   当前能力、使用方式、文档入口。
2. [需求说明.md](C:/Users/pc/Desktop/VSAT_Next/需求说明.md)
   项目目标、输入输出、验收边界。
3. [技术方案.md](C:/Users/pc/Desktop/VSAT_Next/技术方案.md)
   总体架构、算法链、工程方案。
4. [卫星信号覆盖矩阵.md](C:/Users/pc/Desktop/VSAT_Next/卫星信号覆盖矩阵.md)
   各类卫星信号当前代码覆盖层级和下一目标。
5. [研发任务拆分与里程碑.md](C:/Users/pc/Desktop/VSAT_Next/研发任务拆分与里程碑.md)
   当前唯一有效的研发路线图和接下来几轮执行清单。
6. [卫星信息.md](C:/Users/pc/Desktop/VSAT_Next/卫星信息.md)
   领域参考资料，不作为当前实现状态口径。

已停用并删除的重复计划文档：

1. `卫星信号能力扩展执行计划.md`
2. `卫星全信号协议工程交付计划.md`

## 下一阶段

最近几轮按这个顺序推进：

1. `GNSS`：把 acquisition 入口继续压到 `PRN / code-phase / Doppler` 捕获结果。
2. `DVB / CCSDS / AIS`：把公开标准链从首层字段推进到更深的 payload / frame 结构。
3. `LEO OFDM`：把 provider-aware grid entry 推到 signaling / pilot / frame entry。
4. `结果交付`：继续收口 `CLI / 分选 / 文档 / 回归`，保证每轮都是可运行版本。
