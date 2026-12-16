# Horizon用FAST-LIO2の再現

既定の LIO 用に、通常ビルドでは `src/FAST_LIO` を `src/cat_robot` の隣に配置する。上流 [FAST_LIO](https://github.com/hku-mars/FAST_LIO) の ROS2 版と ikd-Tree サブモジュールを使う。
[差分](horizon.patch) はHorizon専用の派生版で、他機種の実行経路を含まない。既存のFAST_LIOとは別の新規checkoutで適用する。上流のLICENSEと各ファイルの表記を保持する。
CAT側は時刻付きPointCloud2を出すlivox_ros2_driverと組み合わせる。上流版だけでは互換性がない。

cat_robotリポジトリ直下から、隣のFAST_LIOが未作成の環境で再現する。以下はソースの準備のみで実機を起動しない。

```bash
set -e
patch="$PWD/patches/fast_lio/horizon.patch"
test ! -e ../FAST_LIO
git clone --branch ROS2 https://github.com/hku-mars/FAST_LIO.git ../FAST_LIO
cd ../FAST_LIO
git switch -c feature/horizon-cat cc3c9e8b1469b33b8072764d6db2348ed6dc597f
git submodule update --init --recursive
test "$(git -C include/ikd-Tree rev-parse HEAD)" = e2e3f4e9d3b95a9e66b1ba83dc98d4a05ed8a3c4
git apply --index "$patch"
test "$(git write-tree)" = 3d9b484d7e93479fe62b5f3ef76df3b448b06d22
```

統合版のローカルHEADは 3dac1649c1165a3ba9b48170fe768125e3de90dc。
当初の試験版 6cfcc2bd9011af40ee4ae673ca75dffe94e3a190 に手順と IMU 間隔の境界試験を追加した。
パッチ適用後のツリーIDで同一内容を確認する。ビルドと固定入力試験、点時刻の形式、出力の制約は適用後のFAST_LIOのREADMEを参照。
新しいシェルで Humble を読み込み、通常の `--packages-up-to cat_navigation` で依存としてビルドする。古い overlay は重ねない。
