# MATLAB 基线目录

本目录用于放置算法原型验证脚本、评测脚本和基线结果。

当前包含：

1. `generate_synthetic_spectrum.m`: 生成与 C++ 演示一致的合成频谱
2. `preprocess_spectrum.m`: 频谱平滑和基线消除
3. `detect_carriers.m`: 动态门限载波检测
4. `estimate_detection_parameters.m`: 带宽、符号率和 SNR 粗测
5. `extract_modulation_features.m`: 提取调制基线特征
6. `synchronize_iq_slice.m`: 粗定时同步和相位同步
7. `extract_constellation_features.m`: 提取同步后的 IQ/星座基线特征
8. `classify_modulation_baseline.m`: 基于频谱和 IQ 特征的调制基线分类
9. `run_baseline_demo.m`: 运行一体化检测基线演示
10. `run_reference_report.m`: 输出与 C++ 对标的参考结果

后续建议继续补充：

1. 载波检测验证脚本
2. 参数测量误差评估脚本
3. 调制识别验证脚本
4. MATLAB/C++ 对标脚本
