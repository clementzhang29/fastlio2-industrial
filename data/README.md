# Historical localization evidence / 历史定位数据

## Five November stationary observations / 11 月 5 日静止观测

| File | Local time (UTC+8) | Snapshots | External-Z minimum to maximum | Peak-to-peak |
| --- | --- | ---: | ---: | ---: |
| [stationary-a.csv](stationary-a.csv) | 12:25 | 15 | −0.03593 to 0.01695 m | 0.05288 m |
| [stationary-b.csv](stationary-b.csv) | 13:49 | 8 | −0.02371 to 0.01254 m | 0.03625 m |

CSV 取自 2026-11-05 现场恢复记录 `final-samples.json`、`1349-final.json`，使用 `external_odometry.z_m` 和 `external_odometry.observed_hz` 两个字段。CSV 的 `sample` 是快照序号。约 10 Hz 指话题观测速率，两个快照之间的时间间隔不由此推定。

The signal is MAVROS external odometry input in the map frame. The peak-to-peak value is max minus min in each window. The samples describe short stationary recovery windows. Flight-controller fused altitude and absolute positioning accuracy require separate evidence.

## Other reported evidence / 其他历史记录

- **4 Oct bench check.** The radar-timing release report gives start-to-end displacements of 0.01151 m and 0.00181 m across two stationary windows with propellers removed. These are the report's measurements.
- **31 Oct log coverage.** The 26 Nov engineering audit recalculated 321.52 s of recorded bags over 330.01 s covered by seven event records (97.43% by duration). The seven records mix event evidence and cannot serve as a count of successful flights.
- **Nantong map comparison.** Page 4 of the Nantong flight-data report compared 0.633 m and 0.164 m lateral residual standard deviations. The audit recalculated a 74.1% reduction within the sample. This comparison uses that report's trajectory and reference method.

短时静态波动、日志覆盖率、样本内横向残差三者各有不同的统计口径。完整日志、地图和工程审计记录可通过项目维护者索取。
