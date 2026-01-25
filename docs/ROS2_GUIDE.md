# MR_SLAM ROS 2 Guide

このドキュメントでは、MR_SLAM（Multi-Robot SLAM）システムのROS 2版の使い方を説明します。

## 概要

MR_SLAM ROS 2は、複数ロボットの協調SLAMシステムをROS 2 Humbleに移植したバージョンです。Apple Silicon (macOS) およびLinux x86_64でのクロスプラットフォーム動作をサポートしています。

### アーキテクチャ

```
センサー (LiDAR + IMU per robot)
         │
         ▼
┌─────────────────────────┐
│  FAST-LIO ROS 2         │  LiDAR-慣性オドメトリ
│  (per-robot)            │  出力: ローカルポーズ、点群
└──────────┬──────────────┘
           │
           ▼
┌─────────────────────────┐
│  LIO Publisher          │  キーフレーム抽出
│  (per-robot)            │  距離閾値ベースのサブマップ配信
└──────────┬──────────────┘
           │
           ▼
┌─────────────────────────┐
│  Elevation Mapping      │  2.5D地形マップ
│  (per-robot)            │  Grid Mapベース
└──────────┬──────────────┘
           │
           ├───────────────────────────┐
           ▼                           ▼
┌─────────────────────────┐   ┌─────────────────────────┐
│  Loop Detection         │   │  Global Manager         │
│  DiSCO/RING/SC          │──▶│  (中央最適化)           │
│  (場所認識)             │   │  GTSAMポーズグラフ      │
└─────────────────────────┘   └──────────┬──────────────┘
                                         │
                                         ▼
                              ┌─────────────────────────┐
                              │  Costmap Converter      │
                              │  (ナビゲーション用)     │
                              └─────────────────────────┘
```

## 動作環境

### サポートプラットフォーム

| プラットフォーム | 状態 | 備考 |
|-----------------|------|------|
| macOS (Apple Silicon) | ✅ サポート | Robostack経由でROS 2 Humble |
| Ubuntu 22.04 (x86_64) | ✅ サポート | ネイティブROS 2 Humble |
| Ubuntu 22.04 (ARM64) | 🔄 未検証 | 動作する可能性あり |

### 必要な依存関係

- ROS 2 Humble
- Eigen3
- PCL 1.12+
- GTSAM 4.0+
- OpenMP (オプション、並列処理用)

## インストール

### macOS (Robostack)

```bash
# Miniforgeがインストール済みの場合
conda create -n mr_slam_ros2 python=3.11
conda activate mr_slam_ros2

# Robostackリポジトリを追加
conda config --env --add channels conda-forge
conda config --env --add channels robostack-staging

# ROS 2 Humbleをインストール
conda install ros-humble-desktop

# 追加の依存関係
conda install eigen pcl gtsam
```

### Ubuntu 22.04

```bash
# ROS 2 Humbleをインストール (公式手順に従う)
sudo apt install ros-humble-desktop

# 依存関係をインストール
sudo apt install libeigen3-dev libpcl-dev
```

## ビルド

### ワークスペースの構成

```
MR_SLAM/
├── Mapping/src/
│   ├── dislam_msgs_ros2/      # メッセージ定義
│   ├── global_manager_ros2/   # 中央最適化ノード
│   ├── elevation_mapping_ros2/ # 地形マッピング
│   ├── costmap_converter_ros2/ # コストマップ変換
│   └── mr_slam_ros2/          # ランチファイル
├── Localization/src/
│   ├── fast_lio_ros2/         # LiDAR-慣性オドメトリ
│   └── dislam_msgs_ros2/      # (シンボリックリンク)
└── LoopDetection/src/
    ├── disco_ros2/            # DiSCOループ検出
    └── ring_ros2/             # RING/RING++ループ検出
```

### ビルドコマンド

```bash
# 環境変数の設定
source /opt/ros/humble/setup.bash  # Ubuntu
# または
conda activate mr_slam_ros2  # macOS

# Mappingパッケージのビルド
cd MR_SLAM/Mapping
colcon build --symlink-install

# Localizationパッケージのビルド
cd MR_SLAM/Localization
colcon build --symlink-install

# LoopDetectionパッケージのビルド (オプション)
cd MR_SLAM/LoopDetection
colcon build --symlink-install
```

### macOSでのrpath設定

macOSでは、ビルド後にライブラリパスの設定が必要な場合があります:

```bash
# 例: fast_lio_ros2の場合
install_name_tool -add_rpath $CONDA_PREFIX/lib \
  Localization/install/fast_lio_ros2/lib/fast_lio_ros2/fastlio_mapping_ros2
```

## 起動方法

### ワークスペースのソース

```bash
# 各ワークスペースをソース
source MR_SLAM/Mapping/install/setup.bash
source MR_SLAM/Localization/install/setup.bash
source MR_SLAM/LoopDetection/install/setup.bash  # オプション
```

### 単一ロボットの起動

```bash
# ロボット1を起動 (FAST-LIO + LIO Publisher + Elevation Mapping)
ros2 launch mr_slam_ros2 robot.launch.py robot_id:=1

# LiDARタイプを指定する場合
ros2 launch mr_slam_ros2 robot.launch.py robot_id:=1 lidar_type:=velodyne

# カスタムトピックを使用する場合
ros2 launch mr_slam_ros2 robot.launch.py robot_id:=1 \
  pointcloud_topic:=/custom/points \
  imu_topic:=/custom/imu
```

### マルチロボットシステムの起動

```bash
# 複数ロボット + 中央システムを起動
ros2 launch mr_slam_ros2 system.launch.py num_robots:=2

# または個別に起動
# ターミナル1: ロボット1
ros2 launch mr_slam_ros2 robot.launch.py robot_id:=1

# ターミナル2: ロボット2
ros2 launch mr_slam_ros2 robot.launch.py robot_id:=2

# ターミナル3: 中央システム (Global Manager + Costmap)
ros2 launch mr_slam_ros2 bringup.launch.py
```

### 個別ノードの起動

```bash
# FAST-LIO単体
ros2 run fast_lio_ros2 fastlio_mapping_ros2 \
  --ros-args -p namespace:=robot_1

# LIO Publisher単体
ros2 run fast_lio_ros2 lio_publisher_ros2 \
  --ros-args -p namespace:=robot_1 -p dis_th:=1.0

# Elevation Mapping単体
ros2 run elevation_mapping_ros2 elevation_mapping_node \
  --ros-args -p robot_name:=robot_1

# Global Manager単体
ros2 run global_manager_ros2 global_manager_node_ros2

# Costmap Converter単体
ros2 run costmap_converter_ros2 costmap_converter_node
```

## ROS 2パッケージ一覧

### dislam_msgs_ros2

分散SLAMシステム用のカスタムメッセージ定義。

**メッセージ:**
- `SubMap.msg` - サブマップデータ (キーフレーム点群、ポーズ)
- `Submap3D.msg` - 3Dサブマップデータ
- `LoopInfo.msg` - ループクロージャ情報
- `Keys.msg` - キーフレームID

**サービス:**
- `GetInitMap.srv` - 初期マップ取得

### fast_lio_ros2

LiDAR-慣性オドメトリノード。FAST-LIO2アルゴリズムのROS 2実装。

**ノード:**
- `fastlio_mapping_ros2` - メインオドメトリノード
- `lio_publisher_ros2` - キーフレーム抽出・配信ノード

**パラメータ (fastlio_mapping_ros2):**
| パラメータ | デフォルト | 説明 |
|-----------|----------|------|
| `lid_topic` | `/velodyne_points` | LiDARトピック |
| `imu_topic` | `/imu/data` | IMUトピック |
| `lidar_type` | `2` | LiDARタイプ (1: Livox, 2: Velodyne, 3: Ouster) |
| `scan_line` | `32` | スキャンライン数 |

**パラメータ (lio_publisher_ros2):**
| パラメータ | デフォルト | 説明 |
|-----------|----------|------|
| `dis_th` | `1.0` | キーフレーム距離閾値 (m) |
| `voxel_size` | `0.2` | ダウンサンプリングボクセルサイズ (m) |
| `namespace` | `robot_1` | ロボット名前空間 |

### elevation_mapping_ros2

2.5D地形マッピングノード。

**ノード:**
- `elevation_mapping_node` - メインマッピングノード

**パラメータ:**
| パラメータ | デフォルト | 説明 |
|-----------|----------|------|
| `robot_name` | `robot_1` | ロボット名 |
| `resolution` | `0.1` | マップ解像度 (m) |
| `local_map_size` | `20.0` | ローカルマップサイズ (m) |
| `min_height` | `-1.0` | 最小高さ (m) |
| `max_height` | `2.0` | 最大高さ (m) |

### global_manager_ros2

中央ポーズグラフ最適化ノード。GTSAMを使用。

**ノード:**
- `global_manager_node_ros2` - メイン最適化ノード

**機能:**
- マルチロボットポーズグラフの管理
- ループクロージャの統合
- グローバルマップの生成

### costmap_converter_ros2

Elevation MapからNav2用コストマップへの変換。

**ノード:**
- `costmap_converter_node` - 変換ノード

**パラメータ:**
| パラメータ | デフォルト | 説明 |
|-----------|----------|------|
| `input_topic` | `/global_map` | 入力トピック |
| `grid_size_x` | `1000` | グリッドX方向サイズ |
| `grid_size_y` | `1000` | グリッドY方向サイズ |
| `resolution` | `0.1` | グリッド解像度 (m) |

### disco_ros2

DiSCO（Differentiable Scan Context）ループ検出ノード。学習ベースの場所認識。

**ノード:**
- `disco_node` - DiSCOループ検出ノード

**パラメータ:**
| パラメータ | デフォルト | 説明 |
|-----------|----------|------|
| `num_robots` | `3` | ロボット数 |
| `num_ring` | `40` | リング数 |
| `num_sector` | `120` | セクター数 |
| `num_height` | `20` | 高さビン数 |
| `icp_fitness_threshold` | `0.10` | ICP適合度閾値 |
| `model_path` | `''` | 学習済みモデルパス |
| `use_gpu` | `true` | GPU使用 |

**依存関係（オプション）:**
- PyTorch: ディープラーニング推論用
- Open3D: 点群処理用
- pygicp: 高速ICP用

### ring_ros2

RING/RING++/Scan Contextループ検出ノード。従来型の場所認識手法。

**ノード:**
- `ring_node` - RINGループ検出
- `ring_plusplus_node` - RING++ループ検出（改良版）
- `scan_context_node` - Scan Contextループ検出

**パラメータ:**
| パラメータ | デフォルト | 説明 |
|-----------|----------|------|
| `num_robots` | `3` | ロボット数 |
| `num_ring` | `120` | リング数 |
| `num_sector` | `120` | セクター数 |
| `dist_threshold` | `0.50` | 記述子距離閾値 |
| `icp_fitness_threshold` | `0.13` | ICP適合度閾値 |
| `icp_max_distance` | `5.0` | ICP最大対応距離 (m) |

**使い分け:**
- `ring_node`: 標準的なループ検出
- `ring_plusplus_node`: 回転・並進推定が改良された版
- `scan_context_node`: 古典的だが高速な手法

## トピック一覧

### ロボットごとのトピック (robot_N名前空間)

| トピック | 型 | 説明 |
|---------|-----|------|
| `/robot_N/velodyne_points` | `sensor_msgs/PointCloud2` | 入力点群 |
| `/robot_N/imu/data` | `sensor_msgs/Imu` | 入力IMU |
| `/robot_N/odom` | `nav_msgs/Odometry` | オドメトリ出力 |
| `/robot_N/cloud_registered` | `sensor_msgs/PointCloud2` | 登録済み点群 |
| `/robot_N/submap` | `dislam_msgs_ros2/SubMap` | サブマップ出力 |
| `/robot_N/elevation_map` | `grid_map_msgs/GridMap` | 地形マップ |

### グローバルトピック

| トピック | 型 | 説明 |
|---------|-----|------|
| `/global_map` | `sensor_msgs/PointCloud2` | グローバル点群マップ |
| `/loop_info` | `dislam_msgs_ros2/LoopInfo` | ループクロージャ情報 |
| `/costmap` | `nav_msgs/OccupancyGrid` | ナビゲーション用コストマップ |

## 設定ファイル

### LiDAR設定 (fast_lio_ros2/config/)

- `velodyne_ros2.yaml` - Velodyne VLP-16/32用
- `ouster_ros2.yaml` - Ouster OS1/OS2用
- `livox_ros2.yaml` - Livox Avia/Mid-360用

### ランチファイル (mr_slam_ros2/launch/)

| ファイル | 説明 |
|---------|------|
| `robot.launch.py` | 単一ロボット起動 |
| `multi_robot.launch.py` | 複数ロボット起動 |
| `bringup.launch.py` | 中央システム起動 |
| `system.launch.py` | 全システム起動 |

## トラブルシューティング

### macOSでライブラリが見つからない

```
dyld: Library not loaded: @rpath/libpcl_io.1.13.dylib
```

**解決方法:**
```bash
install_name_tool -add_rpath $CONDA_PREFIX/lib <executable_path>
```

### パラメータファイルのフォーマットエラー

```
Cannot have a value before ros__parameters
```

**解決方法:** ROS 2形式のYAMLを使用:
```yaml
/**:
  ros__parameters:
    param_name: value
```

### ノード名の重複警告

```
WARNING: Be aware that are nodes in the graph that share an exact name
```

**解決方法:** 各ノードに一意の名前空間を設定するか、`name`パラメータで明示的に名前を指定。

## ROS 1からの主な変更点

| 項目 | ROS 1 | ROS 2 |
|-----|-------|-------|
| ビルドシステム | catkin | colcon |
| パラメータファイル | `param_name: value` | `ros__parameters:` ブロック内 |
| ノード初期化 | `ros::init()` | `rclcpp::init()` |
| コールバック | 関数ポインタ | `std::bind` / ラムダ |
| 時間管理 | `ros::Time` | `rclcpp::Time` |
| ログ出力 | `ROS_INFO()` | `RCLCPP_INFO()` |

## ライセンス

オリジナルのMR_SLAMと同じライセンスに従います。

## 参考リンク

- [ROS 2 Humble Documentation](https://docs.ros.org/en/humble/)
- [FAST-LIO2 Original](https://github.com/hku-mars/FAST_LIO)
- [GTSAM](https://gtsam.org/)
