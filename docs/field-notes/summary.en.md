# Field debugging and AI-assisted engineering

[中文档案](README.md) · [Case index](case-index.json)

The OTIS archive covers September to November 2026. It records site observations, diagnostic reasoning, code changes and verification limits. The commissioning team investigated sensor timestamps and IMU units, duplicate ROS publishers, map persistence, stale transforms, aircraft coordinate frames, and cabinet acknowledgments.

- **Timing and runtime provenance.** Compare sensor timestamps, point offsets, IMU coverage and the library loaded by the running process. The October timing release reported two stationary bench windows after the changes. [Case T01](cases.md#t01-驱动取样时间与-imu-单位)
- **Map and relocalization.** Match the map hash, transform source timestamp and pose continuity. The 11 October investigations found an external-odometry gap and reproduced a guard bypass in an earlier path. The archived November snapshots describe short recovery windows. [Cases L01 and L02](cases.md#l01-定位断流与冻结锚点)
- **Flight and cabinet evidence.** Use the actual command stream and fused feedback to assess tracking. Compare the PLC protocol with the readback and physical task events. The November lateral-offset investigation was read-only and the recording lacked the complete target stream. [Cases F01 and C01](cases.md#f01-飞行偏左与错误订阅类型)
- **DeepSeek Harness work.** The workspace contains tools and proposals for checks, recording, mapping and duplicate-process monitoring. The surviving files document implementation intent. Deployment requires separate evidence. [Harness index](deepseek-harness.md)

The original conversations, logs and meeting records are indexed in the local engineering handover. The published notes summarize individual observations for reuse in development and troubleshooting. [Maintainer profile](https://github.com/clementzhang29)
