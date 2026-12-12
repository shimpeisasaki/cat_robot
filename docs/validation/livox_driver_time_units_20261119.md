# Livox時刻・単位移植 — 2026-11-19オフライン確認

`cat_robot` の開始SHAは `0ed8a7d28f37cc0f289103c0c0c7d0184cbbb555`（clean）。
作業branchは `feat/livox-driver-time-units-20261119`、変更は未commit。
現行のtopic・起動・校正手順は [cat_bringup](../../cat_bringup/README.md)、
時計と単位の正本は [driver契約](../../../livox_ros2_driver/TIME_UNITS.md)。

ドライバが固定offsetとg→m/s²変換を担い、`/livox/imu_si` をCATが受ける。
CATは既存のgyro bias・分散だけを適用する。採用済み校正YAML・取付TFは変更なし。
通常launchからtime bridgeと旧raw topicsを外し、上位の `host_offset` 指定は維持した。
校正ツールは既定のSI入力を保存時にgへ戻し、旧CSV/統計単位を保持する。
補正ノードと校正ツールの購読Depth200はバースト入力向け。既存実測の校正件数や
評価条件は書き換えていない。

移植前17件成功。移植後は新規の専用build/installからHorizon関連をfocused実行し、
21件成功・失敗0・実機power試験1件skip。合成200Hz IMUの10回×20件を全件保持し、
header・gravity・bias一回適用を確認した。入力なしでもSIGINT/SIGTERMで正常終了した。
上位launch fixtureも7件成功し、新しいremap・単位指定・bridge不在を確認。
C++ driver試験4件成功、旧時計との121系列・10,511観測の一致も確認した。

全repoの完全SHA、dirty diff、新規ファイル、入力hash、環境、正確なコマンド、
初回のビルド失敗exit2・native試験失敗exit8とその修正、最終exit0・件数・ログ先は
[driverの検証記録](../../../livox_ros2_driver/validation/time_units_20261119.md)を参照。
生成ログはworkspaceの `log/livox_driver_migration_20261119/`。
これはオフライン検証であり、実機・simulationの受入ではない。
実機200Hz連続性、測定offset、launch全体の終了とStandby再確認は未実施。

## 続く明示許可による実機静止確認

接続済みLivoxで10秒受信し、点群100件、SI/補正後IMU各2,038件（約204Hz）を確認。
共通測定区間の2,385件のstampが前後で全件一致し、加速度保持・bias一回適用・
分散保持を確認した。本測定中offset固定・追加dropなし。起動warmupで1回待ち直し。
23確認項目成功、失敗/skip 0、runner exit 0。両ノード正常終了、Standby state=3、
SDK終了、残存プロセスなしを確認した。採用校正値とTFは変更していない。
[別記の実機記録](../../../livox_ros2_driver/validation/time_units_hardware_20261119.md)に
完全SHA/dirty diff・環境・入力・コマンド・件数・元ログ・未検証条件への導線を残した。
元のオフライン試験や旧実測の失敗を実機合格へ書き換えてはいない。
走行、長時間の時計ずれ、実機時計reset注入、SLAM精度は未検証。

## センサー校正もdriverへ移した後続変更

同日のユーザー指示でgyro bias・分散もdriverに移し、CATの補正ノード・時刻bridge・
旧校正設定/ツールを撤去した。現行はdriverが最終 `/livox/imu` を直接配信する。
校正数値とTFは変更なし。[後続の検証記録](../../../livox_ros2_driver/validation/imu_direct_20261119.md)
にsource/dirty diff、34件成功・実機power 1件skip、直接配信の実機10秒受信と終了確認を記録。
この文書の先行結果は当時の2ノード構成の履歴として保持する。
