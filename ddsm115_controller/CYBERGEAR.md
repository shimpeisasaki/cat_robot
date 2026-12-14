# CyberGear ドライバ

`cyber_cat` の `cat_bringup/bringup.launch.py` は既定で
`ddsm115_controller/cybergear_base_driver` を選ぶ。DDSM115機では
`base_motor:=ddsm115` を指定する。`use_base:=false` ではどちらの
ドライバも起動しない。

## 機体設定

[cybergear.yaml](../cat_bringup/config/cybergear.yaml) をコピーし、
`cybergear_config:=/absolute/path/cybergear.yaml` で選ぶ。実機起動が許可されたときの入口は次のとおり。

```bash
ros2 launch cat_bringup bringup.launch.py cybergear_config:=/absolute/path/cybergear.yaml
```

| 設定 | 値 |
| --- | --- |
| `can_interface` | SocketCANインターフェース。既定は `can0` |
| `host_can_id` | ホストID。既定は 0 |
| `left_motor_id`, `right_motor_id` | Cyber Catの左は1、右は2。相互およびホストと異なる 1–127 |
| `wheel_base`, `R_wheel` | 左右輪中心間距離 0.292 m、タイヤの公称半径 0.075 m。接地時の有効転がり半径は要実測 |
| `left_direction`, `right_direction` | Cyber Catの左は −1、右は +1。空転で前進方向を確認済み |
| `max_speed_rad_s`, `current_limit_a` | 左右輪共通の速度上限と電流上限。機体設定は約 13.33 rad/s と 1 A。公称外周速度は最大指令 1 m/s |
| `allow_drive` | ドライバ単体の既定値は `false`。Cyber Catの機体設定は `true` で、安全ノードの走行許可を待つ |

CANインターフェースはモーターの設定と一致するビットレートでOS側から
有効化する。マニュアルの既定値は 1 Mbit/s。CAN IDとビットレートは
ドライバから書き換えない。モーター側CANタイムアウトの設定と停止挙動は、
走行試験に先立って実機のファームウェアで確認する。
[CyberGearモーター取扱説明書](https://rosmo-robot.github.io/assets/img/CyberGear%E5%BE%AE%E7%94%B5%E6%9C%BA%E4%BD%BF%E7%94%A8%E8%AF%B4%E6%98%8E%E4%B9%A6%20en_compressed.pdf)

`mapping.launch.py` と `navigation.launch.py` にも `base_motor`・
`cybergear_config` を渡せる。

### CANableの接続時にcan0を自動で有効化する

Ubuntuで1 Mbit/sのCANable（gs_usb、1d50:606f）を使う場合、接続中の
`can0` のUSBシリアル番号に限定したudevルールを登録できる。
アダプターを交換した場合は新しい機器で登録し直す。
ワークスペース直下で次の操作を行う。

```bash
src/cat_robot/ddsm115_controller/tools/can0_autostart.sh preview
sudo src/cat_robot/ddsm115_controller/tools/can0_autostart.sh install
```

登録時にはインターフェースの状態を変えない。次のOS起動時またはUSB接続時から
`can0` が追加されるとビットレートを設定し、成功時だけUPにする。
`ip -details link show can0` でUPとbitrate 1000000を確認する。
ROSノードの起動、走行許可、バスオフ時の自動復旧は行わない。
USBを抜き差しする場合は機体停止中に行い、既存の再起動手順を守る。

自動設定の解除は `sudo src/cat_robot/ddsm115_controller/tools/can0_autostart.sh remove`。
管理対象は `/etc/udev/rules.d/90-cyber-cat-can0.rules` だけで、
解除時にも現在の接続は維持する。

## ジョイスティック操作

Xbox配列のA/B/X/Yと右スティックは既存の操作と同じ割り当てを使う。

| 操作 | 動作 |
| --- | --- |
| **B** | BRAKEへ移行し、走行指令と保留中の切替を取り消す |
| **A** | 自動モードを要求。停止・静止・ナビゲーションの準備条件を満たすと外部指令を受け付ける |
| **X** | 手動モードを要求。停止・静止を確認すると右スティックで前後・操舵を操作できる |
| **Y** | 静止を確認してからFREEに移行し、トルクを解除する |

Aは自動走行の許可を要求する操作。Nav2でのゴール設定は別操作。
各モードの操作と手動サービスは[外部指令・走行許可・停止](../docs/control.md)を参照。

## 走行許可と停止

[外部指令・走行許可・停止](../docs/control.md) がROSのインターフェース正本。
CyberGearは `/base_safety/mode` と `/cmd_vel_safe` を使用し、
`/base/state`、`/wheel/odom`、`/diagnostics` を配信する。DDSM115専用保守ツールは
DDSM115の起動時に使用する。

起動時は両輪にSTOPを送る。DRIVE許可の後にゼロ指令を受信してから、停止状態で
速度モード・電流上限・速度ゼロの書込みと読戻しを行う。両輪の有効化応答を
確認した次の周期から速度指令を使用する。片輪の応答喪失・故障、指令期限切れ、
走行許可の消失で停止要求を送る。異常やheartbeat期限切れからの復帰には
いったん非DRIVE状態と安全ノードからの改めての走行許可が必要。

すでに有効化されていて通信が正常な場合、BRAKEでは速度ゼロを指令し続ける。
これは速度制御による制動で、停止位置の保持機能はない。起動直後やFREEからの
遷移、heartbeat消失・通信異常時、ドライバ終了時はSTOPでトルクを解除する。
FREEへは安全ノードが静止を確認してから移行する。FREEや異常停止後は、
新たな走行許可とゼロ指令でのみ有効化する。指令経路の断線や電源断ではPCから
STOPを送信できないため、モーター側のCANタイムアウトと物理停止手段が必要。
ROSの速度入力が500 ms、走行許可heartbeatが300 ms途絶した場合と、
片輪または両輪のCAN応答が途絶した場合に、両輪へSTOPを要求する。
仮想CANで、通信が復帰するだけでは再有効化されないことを確認済み。
2026-12-12の実機では、両輪をFREEにして速度モードを読めることを確認したが、
タイムアウト候補アドレス `0x200c`・`0x2012` の読取りには応答がなかった。
この時点ではモーター側のタイムアウト設定と、物理CAN断での停止は実機で未確認だった。
2026-12-13に同じ左右のモーターを静止状態で調べ、CAN経由のSTOPに両輪とも
停止モード・異常なしで応答することを確認した。`0x200c`、`0x2012`、比較用の
`0xffff` の読出しは、直前に読んだ有効なパラメーターの値を繰り返した。
CANタイムアウトの設定値は特定できず、パラメーターの書込みは行っていない。

同日、台に固定して両駆動輪を床から離し、0.06 m/sの指令で回転中にホストの
送信を中断した。CANロガー上で2.731秒間フレームがなく、安全ノードは約0.32秒で
BRAKEに移行した。無通信中も両輪は回転を続け、送信再開直後のSTOP応答でも
左 −0.7814 rad/s、右 +0.7997 rad/sだった。両輪はそのSTOPの後に停止した。
この試験ではCANケーブルを接続した状態で送信を中断した。現設定で2.73秒以内の
モーター側自動停止は確認できていないため、接地走行には進んでいない。

USB CANアダプターを抜き直した後は、インターフェースを確認し停止状態で
bringupを再起動する。
静止ビットは両輪の新しい正常応答で速度が各1 RPM以下の場合に立つ。
`allow_drive: false` では `/base/state` を0とし、走行許可を拒否させる。
