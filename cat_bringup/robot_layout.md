# Cyber Cat の車体とセンサー配置

[CAD アセンブリ](../cad/Cyber_cat.step)を機体の原本として保管する。
RViz で使う機体モデルは [URDF/Xacro](urdf/experiment_robot.urdf.xacro) にあり、
表示用 STL は [meshes](meshes/) に置く。

## RViz で配置を確認する

ワークスペースのルートで `cat_bringup` をビルドし、モデル表示用の launch を実行する。

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --executor sequential --packages-select cat_bringup
source install/setup.bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=219 ros2 launch cat_bringup robot_model.launch.py
```

起動するのは `robot_state_publisher` と RViz の2ノード。
RViz の地面グリッドは1マス100 mm。`Mounting frames` を展開すると、
レーザー・IMU・カメラなどの原点の表示と、XYZ 軸の大きさ（`Marker Scale`）を調整できる。
ZED-M の TF は既定で左レンズ原点だけを RViz に表示する。ZED-M のモデルを省く場合は
`use_zed:=false` を指定する。

## 座標と寸法

`base_link` の原点は、左右駆動輪の車軸中央の真下の床面に置く。
+X は前、+Y は左、+Z は上。STEP の X/Y/Z から ROS の X/Y/Z への変換は
`(Z, X, Y)` で、STL は mm から m に換算済み。車体メッシュにはベース、フレーム、前板、
センサー取付金具を含める。RPLiDAR、Horizon、GNSS の外形は各センサーフレームを基準としたメッシュ、
駆動輪とキャスターは円柱、ZED-M はメーカーのメッシュで表示する。

| 基準点 | `base_link` からの XYZ（mm） | RPY（度） |
| --- | --- | --- |
| RPLiDAR S1 `RPLIDAR_F` | (100.19, 0, 260) | (0, 0, 180) |
| Horizon レーザー `livox_frame` | (43.542, 0, 314.000) | (178.8742, 9.9861, 0) |
| Horizon IMU `livox_imu_link` | (-15.968, 21.672, 293.883) | (178.8742, 9.9861, 0) |
| ZED-M 左レンズ `zed_left_camera_frame` | (24.501, 31.5, 400.399) | (0, 6, 0) |
| GNSS `gnss_antenna_link` | (0, 0, 514) | (0, 0, 0) |
| キャスター旋回軸 `caster_link` | (-300, 0, 140) | (0, 0, 0) |

ZED-M の筐体メッシュと、`zed_camera_link` 以下の中心・左右カメラ・光学フレームは
[Stereolabs 公式の `zed_description`](https://docs.stereolabs.com/docs/integrations/ros-2/zed-description)
の `zedm` 定義を使う。ベースラインは 63 mm、マウントからレンズ中心までの高さは 13.25 mm。
Cyber Cat に固有の `base_link → zed_camera_link` は、指定の左レンズ座標と
設計上の水平から下向き 6°（正の pitch）から `zed_mount_joint` で逆算する。
RPLiDAR の yaw は既存の向きを使う。Horizon の高さ・roll・pitch は
[床面校正](#horizonの床面校正)で更新した。

Horizon の筐体 STL は旧取付値（XYZ mm は 43.542, 0, 321.532、RPY 度は 180, 25.4, 0）
を基準に STEP から切り出した。筐体を CAD の位置に表示するため、`livox_frame` の
`visual/origin` に「校正後のレーザー姿勢の逆変換 × STL 書き出し時の姿勢」を設定する。
再校正時はこの表示オフセットも再計算する。点群と IMU の TF に表示補正は適用しない。

左右駆動輪の中心間距離は 292 mm。タイヤ外径は指定値の 150 mm（半径 75 mm）を使い、
CAD の外径は約 152 mm、タイヤ幅は 25 mm。キャスターは後方への偏心 35 mm、車輪径 100 mm。
ホイールオドメトリには、モータードライバ側で確認した有効転がり半径を使う。

`/livox/lidar` とオプトインの `/livox/imu` のメッセージフレームは `livox_frame`。
`livox_imu_link` は `livox_frame` の固定子フレームで、
[Livox Horizon User Manual 図 5.1.1](https://www.livoxtech.com/3296f540ecf5458a8829e01cf429798e/assets/horizon/Livox%20Horizon%20user%20manual%20v1.0.pdf#page=17)
の点群座標系での IMU 原点 (−55.12, −22.26, 29.70) mm を使う。両座標系の軸は平行で、
上下反転と前傾は `horizon_joint` で一度だけ適用する。
床面校正後のレーザー原点は CAD より 7.532 mm 低い。IMU 原点も校正済みのレーザー座標系に従う。
CAD の車体水平範囲は前後 −450〜+186 mm、GNSS を含む最大幅は約346 mm。
Cyber Cat の衝突判定は `base_link` で X=−0.450〜+0.190 m、Y=±0.175 m の
外接矩形を使う。URDF の赤い表示はこの矩形。Nav2 の各辺1 cmの余裕込みでは
X=−0.460〜+0.200 m、幅0.370 m。前方の停止帯は X=0.165〜0.440 m、
Y=±0.190 m。これらは CAD に基づく設定で、障害物との停止距離は実機で未確認。
旧車体の測定・採用条件は[校正記録](../../robot_sensor_tests/docs/2026-11-05_calibration.md)に残す。

## Horizonの床面校正

### 2026-12-12 の採用記録（旧値）

採用時の Z は 301.020 mm、roll は 178.9437°、pitch は 9.3766°。
2026-12-12、静止したCyber Catを2か所で測定した。以前のレーザー取付値は
Z=321.532 mm、roll=180°、pitch=25.4°。最初の場所でこのTFを使った2回は、床面の支持率が不足した。
静止IMUから得た約9°のpitchを仮の初期値とし、床面領域を調整して再測定した。
床面の支持率と検証誤差の判定基準は維持した。

| 場所 | 合格数 | Z（mm） | roll（度） | pitch（度） | 検証時の床面誤差 P95 の最大値（mm） |
| --- | --- | --- | --- | --- | --- | --- |
| 最初の場所 | 2 | 304.153〜304.876 | 178.7504〜178.7586 | 9.4767〜9.5104 | 10.92 |
| 移動先 | 2 | 300.966〜301.075 | 178.9430〜178.9444 | 9.3695〜9.3838 | 8.46 |

ユーザーの指示で、移動先で合格した2回の平均を採用した。X・Y・yawには従来の取付値を使う。
壁面はXの評価に必要な広がりを確保できず、床面から得られた項目を採用した。
校正手順は[robot_sensor_tests](../../robot_sensor_tests/docs/cyber_cat_calibration.md#horizonの高さrollpitch)を参照する。
ワークスペースの `log/cyber_cat_horizon_mount.gVyLGL/`、
`log/cyber_cat_horizon_mount_imu_prior.DA29UJ/`、`log/cyber_cat_horizon_mount_second_site.VUmPM8/` に
使用設定、完全SHAと差分、実行コマンド、測定ID、判定と終了コードを保存した。
記録された点群と判定は `data/robot_sensor_tests/cyber_cat/horizon_ground/` にある。
採用後の固定TFで、両地点の合格4セッションの検証用点群をオフラインで再評価した。
全セッションが合格し、床面誤差の P95 は最大11.68 mmだった。
検証ログは `log/cyber_cat_horizon_mount_adopt.b4amLQ/` にある。

### 2026-12-13 の採用記録（15時50分単体）

ユーザー指定で `data/bags/cyber_cat_dual_lidar_20261213T155010/` のみから推定した。
先頭の 10 秒ずつ 2 区間で、各区間の最初の 7 秒を推定、残り 3 秒を検証に使った。
記録時の TF で [Horizon の観測範囲](../../nav2_elevation_difference_costmap_plugin/config/horizon_terrain.yaml)
を選び、水平な床を仮定して約 3 m の円弧も含む全点を等しく重み付けした。
高さの分散を最小にする姿勢を求め、旧 Z を基準に床面高さの最頻値（1 mm 刻み、−13 mm）を引いた。
両区間とも 314.020 mm となり、比較時の整数 mm 値 314 mm を採用した。
X・Y・yaw とレーザーから IMU への相対姿勢は維持した。

検証用 593,051 点での高さの平均誤差は +0.94 mm、絶対誤差 P95 は 7.92 mm。
同じ姿勢で Z を 313 mm にした場合は P95 が 7.34 mm、±5 mm 以内の割合は
80.93% だった。採用値ではこの割合が 83.02% となった。
この評価は記録点群によるオフライン比較で、別環境と変更後の実機動作は未検証。
比較記録は `log/horizon_check_155010_1797165182780/only155010/`、反映後の検証ログは `log/horizon_adopt_155010_1797166689111/` にある。
