# MR_SLAM ROS 2 クイックスタート

最短手順でMR_SLAM ROS 2を起動するためのガイドです。

## 1. 環境準備 (macOS)

```bash
# Conda環境の作成とアクティベート
conda create -n mr_slam_ros2 python=3.11
conda activate mr_slam_ros2

# Robostackの設定
conda config --env --add channels conda-forge
conda config --env --add channels robostack-staging

# 依存関係のインストール
conda install ros-humble-desktop eigen pcl gtsam
```

## 2. ビルド

```bash
cd MR_SLAM

# Mappingパッケージ
cd Mapping && colcon build --symlink-install && cd ..

# Localizationパッケージ
cd Localization && colcon build --symlink-install && cd ..
```

## 3. 環境のソース

```bash
source Mapping/install/setup.bash
source Localization/install/setup.bash
```

## 4. 起動

### 単一ロボット

```bash
ros2 launch mr_slam_ros2 robot.launch.py robot_id:=1
```

### マルチロボットシステム

```bash
# 全システム起動
ros2 launch mr_slam_ros2 system.launch.py num_robots:=2
```

## 5. 動作確認

```bash
# アクティブなノードの確認
ros2 node list

# トピックの確認
ros2 topic list

# オドメトリの確認
ros2 topic echo /robot_1/odom
```

## よく使うコマンド

| 操作 | コマンド |
|------|---------|
| ノード一覧 | `ros2 node list` |
| トピック一覧 | `ros2 topic list` |
| トピック監視 | `ros2 topic echo <topic>` |
| パラメータ一覧 | `ros2 param list` |
| TF確認 | `ros2 run tf2_tools view_frames` |

## トラブルシューティング

**ライブラリエラー (macOS):**
```bash
install_name_tool -add_rpath $CONDA_PREFIX/lib <executable>
```

**ノードが見つからない:**
```bash
source install/setup.bash  # 再度ソース
```

詳細は [ROS2_GUIDE.md](./ROS2_GUIDE.md) を参照してください。
