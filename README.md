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
   当前可做前导同步、Class-A 位置报告和 type-5 静态/航次字段解析。
2. `COSPAS_SARSAT_Burst`
   当前可做突发入口和首层 burst fragment 提取。
3. `DVB_S2_BasebandFrame`
   当前可做 `BBHEADER` 搜索、CRC 校验、`BBFRAME payload` handoff、`TS` 首包头与 `GenericPacket/GSE` 候选入口字段。
4. `CCSDS_TransferFrame`
   当前可做 `ASM` 搜索、主头解析、`APID / packet zone / payload preview / FEC handoff` 字段输出。
5. `TTandC_Burst`
   当前可做 burst sync 和通用头字段解析。
6. `OFDM_BroadbandGrid`
   当前可做循环前缀相关、pilot/signaling/frame-entry 状态输出和插件式 payload handoff。
7. `Navigation_SpreadAcquisition`
   当前可做 GNSS fine-capture 入口，输出 `PRN / code-phase / Doppler / carrier&code lock / nav-bit readiness / pseudorange handoff`。
8. `Analog_NarrowbandMonitor`
   当前可做窄带模拟载波 / 音调监视入口和插件式 audio/video/subcarrier handoff。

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
10. `TARGET_DECODE_RESULT_FIELD`

其中 `TARGET` 行还会给出统一最终解码摘要字段：

1. `final_decode_state`
   统一态：`NoDecode / StandardPartial / StandardDeepDecoded / PluginTaskPending / PluginTaskReady / PluginExecuted / PluginExecutedTerminal`
2. `final_decode_runtime_status`
   插件运行时状态（无插件执行时为空）
3. `final_decode_runtime_result`
   插件运行时结果类型（无插件执行时为空）

## 当前覆盖状态（L4）

当前 catalog 内的所有 decode path 都已经统一推进到 `L4` 语义，但这里的 `L4` 明确分两类：

1. 公开标准链路
   已进入更深一层的 payload/body/table 解析或 handoff，例如：
   `DVB BBFRAME payload / TS / PSI`
   `CCSDS packet body / APID route`
   `TT&C command burst decomposition`
   `AIS message body`
   `COSPAS burst fragment words`
   `GNSS observables / nav-bit handoff`
2. 私有、军规、厂商封闭链路
   已进入统一的 plugin-decode contract，就绪字段包括 `decoder_plugin_family / key / stage / contract`、`payload_fragment_preview_hex`、`service_domain_hint`、`access_pattern_hint`、`plugin_decode_ready`。这类路径的 `L4` 含义是“已可稳定交给专用插件继续深解”，不是虚构完整 payload 语义。

当前分选层也已同步提升：

1. `SORTED_TARGET` 会把满足深解条件的目标提升到 `DeepDecoded`。
2. `TARGET_FRAME_FIELD` 会输出统一的 `deep_decode_stage / deep_decode_scope / deep_decode_contract / l4_contract_ready`。
3. `AnalyzerPipeline` 现在还会产出统一的 `FinalDecodeResult`，把公开标准深解结果和私有 plugin task 收口成一个最终结果对象。
4. 私有链路还会同时保留 `PluginEntry / PluginPrimed / PluginReady` 语义，便于业务侧区分“已识别”和“已具备插件执行条件”。
5. `FinalDecodeResult` 和 parity 的 `final_decode_state` 一致，可直接区分“公开标准深解”与“插件任务/插件已执行”。

## 当前边界

当前工程已经不是“只有调制识别”，但也还没有做到“所有卫星信号全部完整解码”。

当前已做到的层级：

1. 所有已纳入家族都已至少到 `L4` 语义。
2. 公开标准中的一部分链路已进入真实帧同步和更深结构字段解析。
3. 私有体制已能稳定分选到 provider / family / decode-path，并进入统一 plugin contract。

当前已完成的总收口项：

1. `DVB-S2/S2X` 已进入 `BBFRAME payload / TS / PSI/GSE` 入口层。
2. `CCSDS` 已进入 `APID / payload zone / packet body preview / route handoff` 层。
3. `GNSS` 已进入 `PRN / code-phase / Doppler / tracking / nav-bit / observables` fine-capture 层。
4. `LEO OFDM` 已进入 `pilot / signaling / frame-entry / plugin handoff` 层。
5. 非公开标准路径已统一输出 `decoder_plugin_*` 字段，具备稳定插件入口。

当前真实边界：

1. 私有、军规、厂商封闭协议若无规范和样本，不能诚实声称“完整 payload 解码”。
2. 当前工程已把这些链路推进到“公开标准深层字段”或“专有插件 handoff”，后续更多是样本驱动的专用扩展，而不是同类基础能力缺失。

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

## 后续扩展

后续不再是同一类基础 backlog，而是两类增量：

1. 基于真实样本继续加深公开标准的业务层字段。
2. 针对私有体制按 `decoder_plugin_*` 入口补专用解析插件。
