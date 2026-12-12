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
| Horizon レーザー `livox_frame` | (43.542, 0, 321.532) | (180, 25.4, 0) |
| Horizon IMU `livox_imu_link` | (-15.898, 22.26, 301.855) | (180, 25.4, 0) |
| ZED-M 左レンズ `zed_left_camera_frame` | (24.501, 31.5, 400.399) | (0, 25.4, 0) |
| GNSS `gnss_antenna_link` | (0, 0, 514) | (0, 0, 0) |
| キャスター旋回軸 `caster_link` | (-300, 0, 140) | (0, 0, 0) |

ZED-M の筐体メッシュと、`zed_camera_link` 以下の中心・左右カメラ・光学フレームは
[Stereolabs 公式の `zed_description`](https://docs.stereolabs.com/docs/integrations/ros-2/zed-description)
の `zedm` 定義を使う。ベースラインは 63 mm、マウントからレンズ中心までの高さは 13.25 mm。
Cyber Cat に固有の `base_link → zed_camera_link` は、指定の左レンズ座標と
下向き 25.4°から `zed_mount_joint` で逆算する。
RPLiDAR の yaw、Horizon の roll と yaw は既存の向きを採用した。

左右駆動輪の中心間距離は 292 mm。タイヤ外径は指定値の 150 mm（半径 75 mm）を使い、
CAD の外径は約 152 mm、タイヤ幅は 25 mm。キャスターは後方への偏心 35 mm、車輪径 100 mm。
ホイールオドメトリには、モータードライバ側で確認した有効転がり半径を使う。

`/livox/lidar` のフレームは `livox_frame`。ドライバはオプトインの `/livox/imu` にも
現状 `livox_frame` を設定するため、`livox_imu_link` は物理取付位置を表す TF として使う。
CAD の車体水平範囲は前後 −450〜+186 mm、GNSS を含む最大幅は約346 mm。
Cyber Cat の衝突判定は `base_link` で X=−0.450〜+0.190 m、Y=±0.175 m の
外接矩形を使う。URDF の赤い表示はこの矩形。Nav2 の各辺1 cmの余裕込みでは
X=−0.460〜+0.200 m、幅0.370 m。前方の停止帯は X=0.165〜0.440 m、
Y=±0.190 m。これらは CAD に基づく設定で、障害物との停止距離とセンサー外部校正は実機で未確認。
旧車体の測定・採用条件は[校正記録](../../robot_sensor_tests/docs/2026-11-05_calibration.md)に残す。
