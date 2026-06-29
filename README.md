# FALCON

**Fast Adaptive LiDAR Cooperative Observation Network (FALCON)** は、複数車両が観測したLiDAR点群を協調的に共有するためのプロトタイプシステムです。

本リポジトリでは、ROS 2 / DDS / PCLへ接続する前段階の検証として、車両、Coordinator、Broker、受信車両の流れをスタンドアロンC++で再現しています。合成点群を生成し、可動発行領域、車両ランク、点群品質、Broker側の保持・統合・配信処理をシミュレーションします。

## 構成

```text
cpp/
  main.cpp                         起動処理
  pointcloud_sharing_system.*      シミュレーション全体の制御
  vehicle_publisher_node.*         発行車両
  coordinator_node.*               代表cell、可動発行領域、rank決定
  pointcloud_broker_node.*         点群保持、統合、低密度化、再配信
  vehicle_subscriber_node.*        受信要求、PCD保存
  types.hpp                        共通データ型
  utils.*                          cell/window/距離/低密度化などの共通処理
  jsonl_logger.*                   JSON Linesログ出力
  CMakeLists.txt

ros2_ws/src/pointcloud_sharing_ros2/
  package.xml
  CMakeLists.txt
  include/pointcloud_sharing_ros2/protocol.hpp
  src/vehicle_publisher_ros2.cpp
  src/coordinator_broker_ros2.cpp
  src/vehicle_subscriber_ros2.cpp
  launch/simulation.launch.py
```

## 主な処理の流れ

1. 発行車両が自車状態と観測cellメタ情報を生成する
2. Coordinatorが観測品質、予測車両数、通信状態、継続性、重複度、送信コストから代表cellを選ぶ
3. 可動発行領域を代表cell中心の3x3 cellとして生成する
4. 同じ可動発行領域に対して Rank 1、Rank 2、Rank 3 を割り当てる
5. Rank 1/2 は高密度点群、Rank 3 は低密度点群をBrokerへ送る
6. Brokerがフレーム単位で点群を保持する
7. 受信車両の要求品質に応じて、Brokerが点群を選択、統合、低密度化する
8. 受信車両が加工済み点群をPCD形式で保存する

## ビルド

### CMakeを使う場合

```powershell
cd cpp
cmake -S . -B build
cmake --build build
```

### g++で直接ビルドする場合

```powershell
cd cpp
g++ -std=c++20 -Wall -Wextra -Wpedantic main.cpp coordinator_node.cpp jsonl_logger.cpp pointcloud_broker_node.cpp pointcloud_sharing_system.cpp utils.cpp vehicle_publisher_node.cpp vehicle_subscriber_node.cpp -o pointcloud_sharing_system.exe
```

## 実行

```powershell
cd cpp
.\pointcloud_sharing_system.exe
```

実行すると、各フレームのgrant、要求品質、配信点数、Brokerの配信戦略などが標準出力に表示されます。

例:

```text
[frame 0] grants=4 request=high cells=9 delivery_points=330 bytes=7920 strategy=rank-1-high
  vehicle_A cell(1,1) rank=1 quality=high ttl_until=3
  vehicle_C cell(4,2) rank=1 quality=high ttl_until=3
  vehicle_B cell(4,2) rank=2 quality=high ttl_until=3
  vehicle_D cell(4,2) rank=3 quality=low ttl_until=3
```

## 出力

実行後、次のファイルが生成されます。

```text
cpp/logs/
  broker/simulation.jsonl
  coordinator/simulation.jsonl
  subscriber_receiver_1/simulation.jsonl
  vehicle_vehicle_A/simulation.jsonl
  vehicle_vehicle_B/simulation.jsonl
  ...

cpp/output/received/receiver_1/
  000000.pcd
  000001.pcd
  ...
```

ログはJSON Lines形式です。1行が1イベントなので、Pythonやpandasなどで後処理しやすい形式になっています。

## 現在の前提

- C++20
- 可動発行領域は代表cell中心の3x3 cell
- 点群は実LiDARではなく合成点群
- PCD保存はASCII形式
- `cpp/` のスタンドアロン版はROS 2 / DDS / PCLと未接続
- `vehicle_A` はフレーム5で一時的に発行不可になり、Rank 2 fallbackの確認に使える

## ROS 2 / DDS版

ROS 2 / DDSで動かすためのamentパッケージを `ros2_ws/` に追加しています。

このROS 2版では、DDSを直接操作するのではなく、ROS 2のRMW層を通じてDDSを利用します。制御メタ情報は初期実装として `std_msgs/msg/String`、点群本体は `sensor_msgs/msg/PointCloud2` で送受信します。

主なトピックは次の通りです。

```text
/v2x/status
/v2x/region_meta
/v2x/coordinator/window_grant/{vehicle_id}
/v2x/raw/{vehicle_id}/high/pointcloud
/v2x/raw/{vehicle_id}/low/pointcloud
/v2x/request
/v2x/shared/pointcloud
```

ROS 2環境では次のようにビルドします。

```bash
cd ros2_ws
colcon build --packages-select pointcloud_sharing_ros2
source install/setup.bash
```

起動例:

```bash
ros2 launch pointcloud_sharing_ros2 simulation.launch.py
```

Fast DDSを明示的に使う場合は、環境に `rmw_fastrtps_cpp` が入っている前提で次のように指定します。

```bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 launch pointcloud_sharing_ros2 simulation.launch.py
```

現在の実行環境では `ros2` コマンドが見つからなかったため、ROS 2版のビルド・実行確認は未実施です。既存の `cpp/` 以下のスタンドアロン版は引き続きg++で実行できます。

## 今後の拡張候補

- 独自 `.msg` による `VehicleStatus`、`RegionMeta`、`WindowGrant`、`BrokerPointCloud` の型定義
- PCLによるPCD読み込み、cell分割、VoxelGrid低密度化
- QoS設定のBest Effort / Reliable比較
- 発行車両からBroker、Brokerから受信車両への通信量評価
