# SolarXR 协议 Python 代码（生成，勿手改）

由 flatc 22.10.26 从 `SlimeVR-Server-main/solarxr-protocol/schema/all.fbs` 生成，与 Server 版本绑定，
Server 升级后重新生成：

```bash
flatc --python --gen-onefile --gen-all -I SlimeVR-Server-main/solarxr-protocol/schema \
      -o station/third_party/solarxr_py SlimeVR-Server-main/solarxr-protocol/schema/all.fbs
```

用单文件（`--gen-onefile`）是因为 22.10.26 的多文件 Python 输出不生成跨文件 import，跑不起来。
运行时只依赖纯 Python 的 `flatbuffers==22.10.26`。flatc 本身只在生成时需要：
<https://github.com/google/flatbuffers/releases/tag/v22.10.26>（Linux.flatc.binary.g++-10.zip）。
