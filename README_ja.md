<a name="readme-top"></a>

[EN](README.md) | [JA](README_ja.md)

[![Contributors][contributors-shield]][contributors-url]
[![Forks][forks-shield]][forks-url]
[![Stargazers][stars-shield]][stars-url]
[![Issues][issues-shield]][issues-url]
[![License][license-shield]][license-url]

# URDF2USD with ROS Bridge

<!-- INTRODUCTION -->
## 概要

ROS 2対応のモバイルマニピュレータ用URDFを，物理駆動設定（Physics Drives）やセンサー設定を含んだ状態で，NVIDIA Isaac Sim用のUSDファイルへ変換する汎用ツールです．

**Isaac Sim 5.0〜6.2** に対応しています（[互換性表](#compatibility)を参照）．

**主な機能:**
- **ワンコマンド変換:** URDFからUSDへの変換を1行のコマンドで実行可能．
- **モバイルベース対応:** フローティングベース（浮遊ベース）およびナビゲーション用の速度制御ホイールを自動設定．
- **センサーの注入:** カメラ，LiDAR，IMUの設定をYAMLファイル経由で簡単に追加可能．
- **名前空間（Namespace）対応:** マルチロボットシミュレーションのためのROS名前空間を完全サポート．
- **Isaac Simランナー:** 変換に加え，ROS 2 bringup用にIsaac Simを動かすホスト側のパッケージでもあります（`scripts/isaac_sim.sh`，[Isaac Simランナー](#isaac-simランナーros-2-bringup)を参照）．ROS 2コンテナではなくホストのIsaac SimのPythonで動き，エクスポータと同じ`utils/`（ros2_control設定，同梱ROS，ワールド読み込み）を使うため，エクスポートしたUSDと実行中のシミュレーションが一致します．各ロボットのbringupの`sim_minimal.launch.py simulator:=isaac`（sobits_sim_worlds上に構築）がROS 2サービス経由で操作します．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


<!-- GETTING STARTED -->
## セットアップ

ここで，本レポジトリのセットアップ方法について説明します．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


### 環境条件

まず，以下の環境を整えてから，次のインストール段階に進んでください．

| System    | Version                 |
| :-------- | :---------------------- |
| Ubuntu    | 22.04 / 24.04           |
| ROS       | 任意のROS 2ディストリビューション |
| Python    | 3.12                    |
| Isaac Sim | 5.0.0 - 6.2.0           |


> [!NOTE]
> `Ubuntu`や`ROS`のインストール方法に関しては，[SOBITS Manual](https://github.com/TeamSOBITS/sobits_manual#%E9%96%8B%E7%99%BA%E7%92%B0%E5%A2%83%E3%81%AB%E3%81%A4%E3%81%84%E3%81%A6)に参照してください．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


<a name="compatibility"></a>
### 互換性

| Isaac Sim | Python | URDFインポータ                    | LiDARの既定値 | 状態               |
| :-------- | :----- | :------------------------------- | :------------ | :----------------- |
| 5.0       | 3.11   | `URDFParseAndImportFile`（従来）   | PhysX         | 本環境では未検証     |
| 5.1       | 3.11   | `URDFParseAndImportFile`（従来）   | PhysX         | 本環境では未検証     |
| 6.0       | 3.12   | `URDFImporter`（`urdf-usd-converter`） | RTX      | 想定どおり動作する見込み（6.1と同一API），本環境では未検証 |
| 6.1       | 3.12   | `URDFImporter`（`urdf-usd-converter`） | RTX      | 検証済み            |
| 6.2       | 3.12   | `URDFImporter`（`urdf-usd-converter`） | RTX      | 検証済み（ジョイントは`<robot>/Physics`以下に作成される．テンソルビューは最初に1物理ステップが必要） |

インストールされている`isaacsim`のバージョンから，バックエンドが自動で選択されます（[isaac_version.py](utils/isaac_version.py)）．

> [!IMPORTANT]
> Isaac Sim 6.xではPhysX LiDARが廃止されました．`implementation: "physx"`を指定すると警告を出して`rtx`に切り替わり，6.xでは`rtx`が既定値になります．5.xの既定値は`physx`のままです．RTX LiDARの測距範囲はプロファイルの値（`Example_Rotary_2D`: 1〜200 m）になるため，`min_range`/`max_range`で上書きしてください．`min_range`は`minDistBetweenEchosM`も設定します（プロファイルの0.4 mでは，それより近い反射が捨てられます．`min_echo_distance`で上書きできます）．LiDARを囲む見た目のメッシュ（ハウジングなど）はスキャンを遮らないようpurposeが`guide`になります（MJCFエクスポートと同じ判定）．そのためカメラ映像からも非表示になります．`rotation_rate`はスキャン周期，`horizontal_resolution`（度）と合わせて光線数を決めます．1秒あたりの光線数（`rotation_rate`・360 / `horizontal_resolution`）は`Example_Rotary_2D`では40.8 kHzまでです．超えるとIsaacが`Malformed model parameter update`を出力し，スキャンは配信されません．スキャンは常に360度です（OmniGraphのLaserScan経路は`validStart/EndAzimuthDeg`で範囲を狭めると何も出力しません）．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


### インストール方法

1. **Isaac Simのインストール:** Isaac Sim本体以外の外部依存関係はありません．複雑なパス設定の問題を避けるため，[PIPとCondaを使用したインストール（英語）](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/install_python.html#installation-using-pip) を強く推奨します．

2. **リポジトリのクローン:**
    ```sh
    $ git clone https://github.com/TeamSOBITS/urdf2usd_ros
    ```

3. これでロボット記述ファイルの変換準備は完了です．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


<!-- LAUNCH AND USAGE -->
## 実行方法

1. **URDFの準備:** xacroファイルを使用している場合は，単体のURDFファイルに変換してください．
   ```sh
   $ ros2 run xacro xacro -o output.urdf input.urdf.xacro
   ```
> [!TIP]
> Isaac SimがROSパッケージの場所を特定できず，メッシュファイルのインポートに失敗することがあります．その場合，YAMLの`ros_package_paths`でパッケージ名とディレクトリを対応付けてください（5.x・6.xの両方で有効，後述）．ROSがsourceされていれば，6.xは`ament_index`から自動で解決します．URDF内の`package://`を絶対パスに書き換える方法も使えます．

> [!WARNING]
> すべてのジョイント名，リンク名，およびメッシュファイル名は，[Isaac Simの命名規則（英語）](https://docs.omniverse.nvidia.com/usd/code-docs/usd-exchange-sdk/latest/api/group__names.html#group__names_1autotoc_md9) に厳密に従う必要があります（例：ハイフン `-` の使用は避ける）．これに従わない場合，変換に失敗する可能性があります．


2. **ロボットの設定:** テンプレートファイル [robot_template.yaml](config/robot_template.yaml) をコピーし，対象ロボットのジョイント名やセンサーリンクに合わせて内容を編集してください．
> [!NOTE]
> 新しいYAML設定ファイルは [config](config) フォルダ内に配置し，ファイル名にはスペースを含めないでください．

   `ros_package_paths`は，`package://`を解決するためのパッケージ名と絶対パスの対応表です．
   ```yaml
   ros_package_paths:
     my_description: /path/to/my_description
   ```
   URDFが使用するすべての`package://`（メッシュやテクスチャ．センサーやサードパーティの記述パッケージも含む）は，YAMLに記載するか検出可能である必要があります．YAMLにないパッケージは`ament_index`，次に`$AMENT_PREFIX_PATH` / `$COLCON_PREFIX_PATH` / `$ROS_PACKAGE_PATH`（`share/<pkg>`）から探索されるため，ROSをsourceしなくてもこれらの環境変数を設定すれば十分です．解決できないパッケージごとに`WARNING: Unresolved package://<pkg> (N meshes: ...)`を表示してインポートを中止します（`import: {allow_missing_meshes: true}`で続行可能）．
   5.xでは`package://`を書き換えたURDFの一時コピーを使用し（変換後に削除），6.xではインポータの`ros_package_paths`に渡されます．

   **質量のない親リンク:** Isaac 6のインポータは，親リンクに`<inertial>`がない固定ジョイントをワールドに固定し，その子リンクを別のアーティキュレーションルートにしてしまいます．そのため本ツールは，子リンクが質量を持つ場合，そのジョイントの親を，固定結合でつながった最も近い質量を持つ祖先（なければ質量のないクラスタ内で最初の質量を持つリンク）に付け替えます．ジョイントのoriginを合成するため，姿勢とTFフレーム名は変わりません．付け替えたジョイントごとに1行ログを出力します．YAMLに`import: {fix_massless_parents: false}`を指定すると無効になります．すべての対応バージョンで動作し，元URDFの隣に一時コピーを作成して処理します．

3. **環境の確認:** Isaac SimのPython環境が有効になっていることを確認してください（Condaを使用したインストール方法に従った場合，この手順は自動的に行われます）．

4. **スクリプトディレクトリへの移動:**
   ```sh
   $ cd urdf2usd_ros/scripts/
   ```

5. **URDFからUSDへの変換:**
   設定ファイル名（拡張子なし）を引数に指定して，変換スクリプトを実行します．
   ```sh
   $ python3 urdf2usd_ros.py --robot {作成したYAMLファイル名}
   # 例: python3 urdf2usd_ros.py --robot sobit_light
   ```

6. **結果:** 設定済みのUSDファイルが，YAMLファイル内で指定した出力ディレクトリに生成されます．

> [!NOTE]
> **Isaac Sim 6.xの出力構成:** 6.xのインポータは単一ファイルではなくディレクトリ（`<name>/<robot>.usda`，`payloads/`，`Textures/`）を出力します．`files_path.usd`は従来どおり指定したファイルとして生成され，パッケージはその隣の`<USDファイル名>/`に移動し，`<name>.usd`はそのパッケージを参照する薄いラッパーになります（`Physics`バリアントセットの`physx`を選択し，センサーとOmniGraphもここに保存されます）．ラッパーとパッケージのディレクトリは一緒に保管してください．`files_path.usd`がディレクトリの場合は，インポータのメイン`.usda`がそのまま使われます．

> [!NOTE]
> **ROS 2ライブラリ:** ROS 2がsourceされていない場合，スクリプトはIsaac Sim 6.xに同梱のROS 2 Jazzyライブラリ（`ROS_DISTRO=jazzy`，`RMW_IMPLEMENTATION=rmw_fastrtps_cpp`，`LD_LIBRARY_PATH`に`isaacsim.ros2.core/jazzy/lib`を追加．取得済みなら追加コントローラのプレフィックスも，[ros2_control](#ros2_control)参照）で自身を再実行します．`ROS_DOMAIN_ID`と`RMW_IMPLEMENTATION`はどの場合も固定されます．`OMNI_KIT_ACCEPT_EULA`が未設定なら`yes`を設定します．ステージを自分で読み込む場合は，ROS 2拡張を有効化した後に`app.update()`を数回実行してからステージを開いてください（6.1では，有効化直後に開くと`omni.graph.core`がクラッシュしました）．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


### ロボットディスクリプタ

YAMLに`robot_descriptor: <robot_id>`を書くと，ロボット固有の情報を共有の`<robot_id>.robot.yaml`（[sobits_robot_descriptor](https://github.com/TeamSOBITS/sobits_robot_descriptor)）から取得します：`ros2.namespace`，`ros2.topic_joint_states`，`ros2.controllers`，`files_path.urdf`（プレースホルダーのときのみ`<description share>/<urdf.urdf>`），および各`sensors.<name>`の`type`，`parent_link`，`frame_id`（オプティカルフレーム），`image_width/height`，`update_rate`，`rgb`/`depth`/`pcl`とLiDAR/IMUのトピック（LiDARの`points_topic`はRTXグラフにPointCloud2の配信を追加），カメラのストリームごとの`frame_id`と`info_topic`（camera_info），カラーストリームの`compressed`/`compressed_topic`（IsaacのGPUエンコーダによるh264の`sensor_msgs/CompressedImage`．hevcは`rgb.compressed_codec: hevc`．深度の圧縮はありません）です．YAMLに明示した値が常に優先されます．`sensors`はディスクリプタのcamera/lidar/imu名をキーとし，Isaac専用のパラメータ（アパーチャ，クリッピング，回転，LiDARプロファイル，IMUフラグ）のみを記述します．未知の名前はディスクリプタのセンサー一覧を表示して中断し，`requires`で除外されたセンサー（例：`--xacro-arg head_cam_type=realsense`のOrbbec IMU）は通知を出して除外されます．キーのない設定は従来どおり動作します．

ロボットのUSDには`PhysicsScene`も`/clock`パブリッシャーも含まれません．どちらも環境側の役割です（`utils/isaac_world.py`の`ensure_root_physics_scene`，`add_clock_graph`）．Isaac 6.1では，唯一のシーンが参照レイヤー由来だとシミュレーション時間が物理ステップごとに2ステップ進むため，ワールドを組むときはシーンをルートレイヤーに置いてください．`ros2.reset_sim_time_on_stop`（既定false，単調な時間）は，すべてのシミュレーション時間ノードとカメラ/LiDARヘルパーの`resetOnStop`を設定します．

`ros2.publish_tf`（既定true）は，アーティキュレーションルートの親プリムからの変換を`tf`に配信する`ROS2_TF`グラフを追加します．SOBIT HOMEでは無効です．固定されたURDFの辺は`robot_state_publisher`が`/tf_static`に，`odom` -> `base_footprint`はスワーブコントローラが配信するため，このグラフはベースの移動を`base_link` -> `plate_middle_link`として重複させるだけです．真値は`/tf`には配信しません．`ros2.ground_truth.enabled`（既定false，SOBIT HOMEでは有効）を指定すると，`ROS2_GroundTruth`グラフが`<ns>/<topic>`（既定`isaac/ground_truth`．MuJoCoのbringupの`mujoco/ground_truth`に対応）に`nav_msgs/Odometry`を配信します．姿勢は`child_frame_id`（既定`base_footprint`）のワールド（ステージ）座標での姿勢で，`IsaacReadWorldPose`で読んだシャーシ（アーティキュレーションルート）の姿勢を，シャーシから`child_frame_id`への固定オフセットだけずらしたものです．`header.frame_id`は`frame_id`（既定`world`．ロボットは原点から離れた位置に出現するため，車輪の`odom`ではなくステージ座標系）です．速度は`IsaacComputeOdometry`の値で，シャーシ原点・シャーシの軸で表されます．

- **解決順序：** `--descriptor ID|PATH`（なければ`robot_descriptor`キー）．IDは，既存のファイルパス，`$SOBITS_ROBOT_DESCRIPTOR_PATH`（コロン区切りのファイル／ディレクトリ），`ament_index`，`$AMENT_PREFIX_PATH` / `$COLCON_PREFIX_PATH`の順に探します．
- **ローダーのimport（ROS不要）：** venvにインストール（`uv pip install -e <src>/sobits_robot_descriptor`），または`$SOBITS_ROBOT_DESCRIPTOR_PYTHONPATH`，amentプレフィックス，隣のチェックアウト`../sobits_robot_descriptor`．
- **バリアント：** `--xacro-arg K=V`（複数指定可）でディスクリプタのバリアント（例：`head_cam_type`）を選択します．
- **コントローラ：** `ros2.controllers.<name>.topic`は関節状態サブスクライバが使うコントローラ名（`body_position_controller`など．完全なトピック名ではありません）で，`<name>`はグループ名（`head`，`body`，`arm_left`，...，`wheel_drive`），`type`はコントローラの種類です．`interface: diff_drive`のベースコントローラは関節状態のエントリにはならず，`ros2.mobile_base`（`wheel_joints`，`wheel_radius`，`wheel_base`，`topic_cmd_vel`，`topic_odom`，`frame_odom`，`frame_base`，`enabled: true`）を埋めます．YAMLに明示したキーが優先されます（`mobile_base: {enabled: false}`で無効化できます）．

```sh
$ SOBITS_ROBOT_DESCRIPTOR_PATH=/path/to/sobit_home_description/config python3 scripts/urdf2usd_ros.py --robot sobit_home
```
`config/sobit_home.yaml`が基準です．SOBIT HOMEは`tests/convert_and_check.py`の32項目（ヘッドカメラ，両ハンドカメラ，前後LiDARと各点群，ros2_controlの設定とグラフ）を32/32でパスします．2つのスキャンは実機と同じくROS側（`sobit_home_bringup`の`merge_2_scan.launch.py`）が`lidar_scan`に統合し，Orbbec IMUはドライバが配信しないためエクスポートしません． `config/sobit_light.yaml`はSOBIT LIGHT用の同形式の設定です（Kachaka差動駆動ベースはros2_controlの`wheel_controller`，[ros2_control](#ros2_control)参照，URDFはディスクリプタのxacro引数`simulator:=gz`で生成し`file://`メッシュパスを`package://`に置換）．

### ros2_control

`ros2.control.enabled`（既定：Isaacに`isaacsim.ros2.control.ROS2ControlManager`ノードがあるとき，つまり6.1以降で有効）と`robot_descriptor`があると，ロボットには`ROS2_JointStates`，`ROS2_Ctrl_*`グラフ，`diff_drive`ベースの`ROS2_MobileBase`の代わりに`ROS2_Control`グラフ（`OnPlaybackTick` -> 関節ルートの`ROS2ControlManager`）が1つ作られます．Play後の最初のtickで，IsaacはUSDからURDFを合成し（ドライブを持つ関節はすべてposition/velocity/effortのコマンドインターフェースを持ち，mimicの従属関節は状態のみ），`/<ns>/robot_description`にlatchし，`controller_manager`をプロセス内で起動します（`/<ns>/controller_manager`，シミュレーション時間）．TF，カメラ，LiDAR，IMUのグラフは変わりません．

- **生成されるYAML：** CLIはディスクリプタから`<usdのディレクトリ>/<usdのstem>_ros2_control.yaml`（`ros2.control.config_path`で変更可）を書き出します：`controller_manager`（`update_rate`，既定100，`use_sim_time: true`），`joint_state_broadcaster`（`/<ns>/joint_states`を配信），およびディスクリプタの`controller`名を持つグループごとのコントローラです．`interface: trajectory` -> `JointTrajectoryController`（`kind`に応じて`command_interfaces: [position]`または`[velocity]`），`interface: group` -> `JointGroupPositionController` / `JointGroupVelocityController`，`diff_drive`ベース -> `DiffDriveController`（ディスクリプタの`left_joints`/`right_joints`による`left/right_wheel_names`，`wheel_radius`/`wheel_separation`，`odom_frame`/`base_frame`，`open_loop`，`enable_odom_tf`，`sobit_light_control/config/gz_controllers.yaml`と同じ±1.0の制限）．キーには`/**/`の名前空間ワイルドカードを使います．`ros2.control.controllers.<name>`はそのコントローラのパラメータに再帰的にマージされます（`type`でプラグインを指定，`type`付きの新しい名前でコントローラを追加，`controller_manager`でマネージャを調整）．`ros2.control.diff_drive: false`で差動駆動を`ROS2_MobileBase`に残せます．除外関節は参照されません．
- **ROS側からコントローラを有効化**（同じ`ROS_DOMAIN_ID`）．例：SOBIT LIGHT
  ```sh
  $ ros2 run controller_manager spawner joint_state_broadcaster head_position_controller arm_position_controller \
      hand_position_controller wheel_controller -c /sobit_light/controller_manager
  ```
- **差動駆動：** Jazzyの`diff_drive_controller`は`/<ns>/<controller>/cmd_vel`を`geometry_msgs/TwistStamped`のみで購読し，スタンプはシミュレーション時間である必要があります（例：`teleop_twist_keyboard --ros-args -p stamped:=true -p use_sim_time:=true -r cmd_vel:=/sobit_light/wheel_controller/cmd_vel`）．`<controller>/odom`と，`/tf`に`odom` -> `base_footprint`を配信します．ディスクリプタの`mobile_base.command_topic`へのリマップはしません．
- **`/clock`が必要：** ロボットはクロックを持たないため，環境ごとに追加してください（`utils/isaac_world.add_clock_graph`）．
- **プラグイン：** Isaac 6.1に同梱されているのは`joint_trajectory_controller`，`joint_state_broadcaster`，`imu_sensor_broadcaster`，`force_torque_sensor_broadcaster`のみです．`scripts/fetch_ros2_controllers.py`はJazzyの`diff_drive_controller`，`position_controllers`，`velocity_controllers`（および`forward_command_controller`，`tracetools`，`libfmt9`，lttng-ust，liburcu）のdebを`~/.cache/urdf2usd_ros/ros2_jazzy_extra`（`$URDF2USD_ROS_EXTRA_PREFIX`）に展開し，`ldd`で確認します．`ensure_bundled_ros`はこのプレフィックスを`AMENT_PREFIX_PATH` / `LD_LIBRARY_PATH`に追加します．SOBIT HOMEのベースコントローラは自作の`swerve_steering_controller_cpp`でdebがありません．ビルドのたびにcolconのinstallフォルダの`lib`と`share`を`<prefix>/opt/ros/jazzy/`へコピーしてください．コピーしないとIsaacでベースが起動しません．Isaacのpythonで一度実行してください：
  ```sh
  $ cd IsaacLab && uv run --no-sync python /path/to/urdf2usd_ros/scripts/fetch_ros2_controllers.py
  ```
- **環境変数の固定：** プロセス内の`controller_manager`は`ROS_DOMAIN_ID` / `RMW_IMPLEMENTATION`をプロセスの環境変数から，OmniGraphノードは`ROS2Context`の入力から取得します．`ensure_bundled_ros(domain_id)`はIsaac起動前に両方の変数を固定し（`rmw_fastrtps_cpp`），ROSがsourceされている場合も両者を一致させます．
- **実行プロセス：** シミュレーションを再生するプロセスでは，`SimulationApp`の前に`ensure_bundled_ros(domain_id=<ros2.domain_id>)`を，Playの前に`utils.ros2_control.enable()`を呼んでください．`isaacsim.ros2.control`を有効化し，`urdf_synth._prune_to_control_tree`を修正します：Isaacの実装は副次的な制御ルート（`base_link`上の車輪，`arm_base_link`上のアーム）へつながる関節を削除してしまい，コントローラマネージャが"Two root links found"で失敗します．修正版は制御関節の本当の最上位リンクから到達できるものをすべて残します．

### 圧縮画像

Isaacは圧縮RGBストリームをH.264/HEVCの`sensor_msgs/CompressedImage`（JPEG/PNGではない）として配信するため，`image_transport`ではデコードできません．ROS側で[IsaacSim-ros_workspaces](https://github.com/isaac-sim/IsaacSim-ros_workspaces)の`isaac_compressed_image_decoder`を使ってデコードしてください（`ros2 run isaac_compressed_image_decoder decoder_node`，PyAVが必要）．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


### 関節ドライブゲイン

YAMLのゲインはSI単位です（回転関節: N·m/rad，N·m·s/rad，直動関節: N/m，N·s/m）．USDは回転ゲインを度単位で保持するため，書き込み時に ×π/180 で変換します．関節ごとにSI値，USD値，ゲインから求まる固有振動数が出力されます．

- **`default_drive.mode: auto`（推奨）:** 関節ごとに `k = max(I_max·(2πf)², τ_g,max / e_max)`，`d = 2ζ·sqrt(k·I_max)` を計算します．`I_max` と `τ_g,max` は子リンク以下全体の慣性と重力トルクの上限（URDFのinertialから算出，姿勢非依存），`f`，`ζ`，`e_max` は `natural_frequency`（Hz），`damping_ratio`，`max_sag_deg` / `max_sag_m` です．手首や指のような軽い関節には肩よりずっと小さいゲインが設定されます．
- **`default_drive.mode: servo`:** 実機サーボの位置制御を再現します．`actuators:` で関節名のパターンをサーボの型番に対応付けます（`utils/actuators.py`，ROBOTIS e-Manualの値）．Dynamixel Xシリーズ（PIDの出力がそのままPWM）では `k = effort·(P/128)·(pulses/2π)/PWM_max`（PWMが飽和する剛性），`d = effort/velocity`（モータの逆起電力の傾き）です．`effort` と `velocity` はURDFの関節制限（停動トルクと無負荷回転速度），`P` は型番既定の `Position P Gain`（エントリで `p_gain` を指定可）です．`count: n` は1関節をn個のサーボで駆動する場合で，データシートのトルクは型番のn倍になります（`{model: XM540-W270, count: 2}`）．Dynamixel Pシリーズ（位置・速度・電流のカスケードで定常的なたわみなし）と型番のない関節はautoのゲインのままです．ゲインは関節が支える物（エンドエフェクタなど）に依存しません．変換後にエンドエフェクタを取り付けるロボットにはこれが必要です（エンドエフェクタなしで変換したロボットのautoゲインはエンドエフェクタなしの負荷で決まります）．
- **サーボのアーマチュア（全モード）:** `actuators:` の関節には，サーボの減速後のロータ慣性をアーマチュアとしてUSD（`physxJoint:armature`）とMJCFに設定します．エントリの `armature`，なければ型番の `rotor_inertia·gear_ratio²` の `count` 倍です（`utils/actuators.py`．減速比はROBOTISの値，ロータ慣性はROBOTISが公開していないため同サイズのコアレスモータからの推定値）．ロータの値がない型番（PH54）と型番のない関節には設定しません．アーマチュアなしでは，軽い先端リンクのデータシートゲインがMuJoCoの1 msステップでω·dt 1.5に達し，手が指令周期で振動して把持した缶が抜けました（SOBIT HOME）．`tests/check_mjcf.py` は，ホーム姿勢・1 msで `sqrt(kp / M_ii)·dt` が0.7を超える位置サーボを失敗にします．
- **制限の警告（全モード）:** 子リンク以下の重力負荷（最悪姿勢，括弧内はゼロ姿勢）がURDFのeffortを超える関節と，`actuators:` の関節でeffortまたはvelocityが型番のデータシートと異なるもの（倍率をかけたeffortなど）を変換時に表示します．
- **速度制御関節:** `joints:` で `stiffness: 0.0` を指定すると剛性0のままになり，`damping`（省略時は `default_drive.velocity_damping`）が使われます．
- **手動:** `mode` を省略して `default_drive.stiffness` / `damping` を指定すると全関節に同じ値を使います．個別の関節は `joints:` で上書きでき，autoモードでも上書きが優先されます．
- **質量のないリンク:** `<inertial>` のないリンクにはPhysXが既定の質量（形状なしは1 kg，visualありは密度から算出）を割り当て，警告を表示します．URDFにinertialを追加してください．

### 初期姿勢

Isaacはすべての関節をURDFのゼロ姿勢で読み込むため，ロボットの一部が床下に入ることがあります．初期姿勢はURDFの `<ros2_control>`（`<state_interface name="position">` の `initial_value`，rad または m）から取得し，YAMLの任意のトップレベルキー `initial_pose: {関節名: 値}`（SI単位）で上書き・追加できます．回転関節の値はUSD用に度へ変換され，ドライブ目標とジョイント状態（`PhysicsJointStateAPI`）の両方に書き込まれるため，ロボットはその姿勢で開始し保持します．同じ値は `newton:angular:position` / `newton:linear:position` にも書き込まれ，NewtonのUSDインポータはここから開始位置を読みます．関節リミット（`physics:lowerLimit`/`upperLimit`）を超える値はリミットにクランプされ通知が出力されます（例: URDFの `initial_value` -1.571 radは-90°のリミットをわずかに超えます）．速度制御の関節はスキップされ，存在しない関節には警告が出ます．

### 接触摩擦

URDFのリンクごとの `<gazebo reference="LINK"><mu1>..</mu1><mu2>..</mu2></gazebo>` の摩擦をUSDに引き継ぎます．各リンクについて `<robot>/PhysicsMaterials/<link>` に `UsdShade.Material` を作り，`UsdPhysics.MaterialAPI`（`staticFriction` = `dynamicFriction` = `mu1`，反発係数0．PhysXのマテリアルは等方なので `mu2` は無視されます）と `PhysxMaterialAPI` の `frictionCombineMode` を設定し，`physics` purposeでそのリンク自身のコリジョンプリムにバインドします．結合モードの既定はGazebo/ODEと同じ `min` です（PhysXの既定は床との平均）．例えばSOBIT LIGHTのKachakaキャスターのリンクは `mu=0` で，キャスターが摩擦の大きい床に固定されず滑ります．任意のYAMLキー `friction: {combine_mode: min, links: {link: mu}}` でURDFの値を上書き・追加できます．NewtonのUSDインポータは形状の摩擦をバインドされた物理マテリアルの `physics:dynamicFriction` から読み，PhysXの結合モードは読みません．コードは `utils/urdf_friction.py` です．

### 交換可能なエンドエフェクタ

ロボットの設定に `end_effectors:`（マウント，既定値，タイプごとの変換設定・xacro引数・マウントに付けるロボット側のxacro引数）がある場合，ロボットはエンドエフェクタなしで，各エンドエフェクタは単体でマウントの側ごとに一度，それ自身の設定とディスクリプタで変換します（例: `config/en02_op.yaml`，`en02_op_description/config/en02_op.robot.yaml`，`--xacro-arg side=left`）．`scripts/export_end_effectors.py --robot sobit_home --container <ROSコンテナ>` はxacroを展開し（`--container` でxacroをそこで実行，メッシュパスは `package://`），それぞれを `--mjcf` 付きで変換し，各タイプの各マウントでのフランジを `<robot>.manifest.json` に書きます（そのタイプをそのマウントに付けたロボットxacroで，エンドエフェクタのルートリンクからエンドエフェクタなしのロボットのリンクまでの固定ジョイント）．出力は `output/<robot>.usd|.xml` と `output/end_effectors/<type>_<side>/` です．変換ごとに `<asset>.manifest.json`（リンク，アーティキュレーションルート，ROSグラフノード，コントローラYAML）も書くので，合成にpxrは要りません．sobits_sim_worlds の `import_robot_assets.py` が両方をエクスポートにコピーし，その `end_effectors.py` が起動時に選ばれたエンドエフェクタを取り付けます（Isaac: 両方を参照し固定ジョイントでつなぐレイヤとマージしたコントローラYAML，MuJoCo: フランジのボディの下にエンドエフェクタのボディ）．このようなロボットはservoモード（上記）にしてください．エンドエフェクタなしで変換したロボットのautoゲインはエンドエフェクタなしの大きさになります．

`sensor_mounts:` は交換できるセンサに同じことをします（SOBIT HOME: `head_camera: {type_arg: head_cam_type, types: [orbbec, realsense], config: "sobit_home_head_camera_{type}"}`）．ロボットは `type_arg` をnoneにして変換し，各タイプは単体でそれ自身の設定とディスクリプタ（`config/sobit_home_head_camera_<type>.yaml` にそのカメラのIsaacのアパーチャ，`sobit_home_description/config/sobit_home_head_camera.robot.yaml` にストリーム）で `output/end_effectors/<type>_<mount>/` に変換し，フランジはモジュールの最初の質量のあるボディまでです．可動ジョイントのないモジュールはXform（またはボディ1つ）として読み込まれ，NewtonはジョイントのないモデルからMJCFを作れないので，MJCFはそれを付けて変換したロボット（`with_robot/`）から切り出します（そのロボットがフランジのリンクの下に持ち，センサなしのロボットにないボディとそのメッシュ）．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


### Isaac Simでの可視化

複雑なシミュレーションを実行する前に，生成されたアセットを可視化してテストすることをお勧めします．

1. Isaac Simを起動します．
   ```sh
   $ isaacsim
   ```

2. 新しく生成されたUSDファイルを開きます．
3. **再生ボタン (▶)** をクリックして，物理シミュレーションを開始します．
4. ロボットの関節を手動で操作し，正しく可動することを確認します．
5. ロボットが目標位置に到達できない，または挙動が不安定な場合は，ドライブゲイン（関節ドライブゲインの節を参照）を調整し，USDを再生成してください．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


### Isaac Simランナー（ROS 2 bringup）

SOBITSロボットのbringup用にIsaac Sim 6.1をホストで動かす．ROS 2コンテナは`isaacsim.ros2.sim_control`の`simulation_interfaces`サービス経由で操作する（クライアント：`ros2 run sobits_sim_worlds isaac_sim_control.py`，bringup：`sim_minimal.launch.py simulator:=isaac`）．ワールドとロボットのUSDは[sobits_sim_worlds](https://github.com/TeamSOBITS/sobits_sim_worlds)の`export/`（以下`<export>`）にある．ホストの前提条件はそのREADMEを参照．

ランナーはホストで手動起動し，そのまま起動したままにする．ROS 2ブリッジと`isaacsim.ros2.sim_control`を有効にしたあと，待機状態になる．
既定のドメインは69（シェルの`ROS_DOMAIN_ID`ではない），RMWはCycloneDDS，CycloneDDSのURIは`sobit_home/cyclonedds_local.xml`（ループバック）．

```sh
$ scripts/isaac_sim.sh [--headless | --viewer] [--gpu-physics] [--off GRAPH,...] [--domain 69] [--rmw rmw_cyclonedds_cpp] [--cyclonedds-uri file://…]
$ scripts/isaac_sim.sh --world <export>/usd/rcw2026_arena.usda --robot <export>/usd/robots/sobit_home/sobit_home.usd --pose -6 1.5 0 0 --play
```

`--world`と`--robot`は，コンテナを使わずホストだけで動作を確認する場合に使う．待機状態になると`READY …`を表示する．
`--viewer`はビューポートだけの最小ウィンドウにし（Stage／Property／Consoleなどのパネルを隠す），生成されたロボットにカメラを向ける．
PhysXは既定でCPUで動く（MBPブロードフェーズ）．ロボット1台とドア数枚の規模ではGPUパイプラインの固定コストが支配的で，全センサ有効のGUIで`/clock`が22→41 Hzになった（RTX 3080 Ti）．GPUアーティキュレーションのスリープ停止も起きない．学習用途（多数のロボット，tensor API）では`--gpu-physics`でGPUダイナミクスに戻す．`--headless`では非表示ビューポートの描画も止める．

| 変数 | 既定値 | 説明 |
| --- | --- | --- |
| `ISAACSIM_PYTHON` | （未設定） | `isaacsim`がインストールされたPython．`ISAACLAB_DIR`より優先される． |
| `ISAACLAB_DIR` | `~/Documents/IsaacLab` | `.venv`を`uv run --no-sync`で使うIsaacLabのチェックアウト． |

ランナーは，開いたすべてのステージにルートレイヤーで物理シーンがなければ物理シーンを追加し，`/clock`グラフも追加する．
円柱コライダーは凸メッシュとして扱う（`/physics/collisionApproximateCylinders=true`，`--kit-arg`で上書き可）．PhysXのカスタム形状のままだと，YUBIの凸包の指が缶をすり抜けた．
生成したロボットごとに`controllerConfig`を絶対パスに解決する（ノードはROSに`--params-file`として渡し，相対パスは作業ディレクトリ基準になるため）．変換器はロボットUSDからの相対パスを書き込み，他のマシンで焼き込まれた絶対パスはUSDの隣の`<robot>_ros2_control.yaml`にフォールバックする．

生成されたエンティティには`mujoco_sim_server`と同じものが与えられるため，ロボットのlaunchはどちらのシミュレータでも同じになる（`utils/entity_drive.py`）．
`entity_namespace`はエンティティのROSノード（カメラ）の名前空間になる．`ROS2_Control`グラフが無効（`graphs_off`）のアーティキュレーションは，`SimEntitySystem`（`server:=/isaac_sim`）向けに`/isaac_sim/<entity>/joint_states|joint_commands`で関節状態と指令をやり取りする．生成前に`/isaac_sim`に設定した`pose_drives.<entity>.<key>`は，そのルートに姿勢ドライブ（物理ステップごとに，質量で正規化しクランプしたPDレンチ＋重力補償．キネマティックボディは目標位置に置く）と`/tf`の`world -> <root>`を与える．駆動中のルートが発散した（PhysXの破綻）場合は，警告を出して0.25秒前の位置に静止状態で戻す．
フローティングリグ`<hand>_floating`（`<hand>_description`の`sim_minimal.launch.py simulator:=isaac`，例：`en02_op_floating`）がこれらを使う．そのヘッドカメラはIsaacのPythonで一度`scripts/export_camera.py --out <export>/usd/sensors/head_camera/head_camera.usda`を実行して作成する．

#### 性能メモ

`rcw2026_arena`＋SOBIT HOME，全センサ，ヘッドレス，RTX 3080 Ti，20コアで計測（ステップ1/60 sでの`/clock` Hz，60が実時間）．
GPU PhysX: 24．CPU PhysX（既定）: 49，さらに物理をメインスレッドに（`numThreads=0`，既定）: 53．
RT2の`retrace=0.1`，テクスチャストリーミング無効，ヘルパの`frameSkipCount`（レンダプロダクトは毎フレーム描画され，配信だけ半減）は効果なし．
非同期レンダリングはROSグラフが止まる．残るのはセンサ描画（レンダプロダクト5つで約12 ms/フレーム）なので，タスクに不要なものを
`--off`や launch の`enable_*`で切るか，記述子の解像度を下げる．`--kit-arg=--/path=value`，`--cpu-threads N`，`--set GLOB:attr=value`は
各自の実験用．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


### テスト

ロボットを変換し，結果（アーティキュレーション，自由度数，ドライブゲイン，センサー，OmniGraphノード型，ros2_controlのYAMLとグラフ，120フレームの物理演算，ROS 2コンテキスト）を検証します．Isaac SimのPython環境で実行してください．
```sh
$ python3 tests/convert_and_check.py --robot {YOUR_ROBOT_YAML_FILE_NAME} [--urdf FILE] [--usd FILE] [--package-path NAME=PATH] [--descriptor ID|PATH] [--xacro-arg K=V] [--skip-step-test]
# Isaac Lab venv: cd IsaacLab && uv run --no-sync python /path/to/urdf2usd_ros/tests/convert_and_check.py --robot ...
```
PASS/FAILの表を表示し，失敗があれば非ゼロで終了します．
動的チェックは（USDには保存されない）セッションレイヤー上の地面で実行します：`hold pose at zero target`，`step tracking`（位置駆動の各自由度を0.3 rad / 0.1 mだけ動かし，0.02 rad / 0.01 m以内で追従，他の自由度は0.03 rad以内），`mimic joints coupled`（URDFの`<mimic>`従動関節が主関節に20%以内で追従），`base stays put`（保持中のルート移動0.02 m未満，ステップ全体で0.10 m未満）．
`--skip-step-test`でステップとmimicのチェックを省略できます（約41x180フレーム分）．
マシン固有のパスはコミットするYAMLに含めず，`--urdf`，`--usd`，`--package-path`（複数指定可，`scripts/urdf2usd_ros.py`でも可）で渡すか，Git管理外の`config/{robot}.local.yaml`で上書きしてください（同じ構造で`files_path`や`ros_package_paths`のみ記述でき，コミット済みYAMLにマージされます）．`scripts/urdf2usd_ros.py`は`--config PATH`も受け付けます．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


### MJCFの出力

変換したロボットは，同じドライブゲイン，mimic結合，初期姿勢をもつMuJoCoのMJCFとしても出力できます．USDは[Newton](https://github.com/newton-physics/newton)のUSDインポータで読み込み，そのMuJoCoソルバで出力するため，Isaac Simは不要です．Python環境に `newton`（`newton_usd_schemas`，`warp` を含む）と `mujoco` が必要です（Isaac Labのvenvには両方あります）．

```sh
# 変換の直後に出力（scripts/usd2mjcf.py を別プロセスで実行）
$ python3 scripts/urdf2usd_ros.py --robot sobit_home --mjcf [PATH]
# 既存のUSDから出力
$ python3 scripts/usd2mjcf.py --robot sobit_home [--usd FILE] [--urdf FILE] [--mjcf FILE] [--ground]
# Isaac Lab venv: cd IsaacLab && uv run --no-sync python /path/to/urdf2usd_ros/scripts/usd2mjcf.py --robot ...
```
既定の出力先はUSDのパスの拡張子を `.xml` にしたものです．`files_path.usd` と初期姿勢（URDFの `ros2_control` + YAMLの `initial_pose`）は変換と同じYAMLから取得します．Python API: `utils.mjcf_export.export_mjcf(usd_path, mjcf_path, initial_pose=None, ground=False, keep_prims=None)` はボディ・関節・アクチュエータ・メッシュ・等式拘束の数を返します．NewtonのUSDスキーマを先に登録する必要があるため，USDステージを開く前に `utils.mjcf_export` をimportしてください（順序が逆だとmimic関節が失われるため，出力はエラーで停止します）．

- **読み込み前に除去するもの**（メモリ上のみ，USDは変更しません）: 型が `OmniLidar`，`IsaacImuSensor` のプリム，`*Graph` のプリム（ROS 2のOmniGraph），`http(s)://` や `omniverse:` のアセットを参照するプリム（RTX lidarのプロファイル．残すとコンポジションエラーになります）．カメラは残します（Newtonは無視します）．その他は `--keep-prim PATH` で残せます．
- **内容:** ボディと関節はURDFのリンク名・関節名のまま（浮遊ベースの関節は `root`），位置ドライブごとに `<position>` アクチュエータ（`kp`/`kv` はSI単位でUSDと同じ値），`stiffness: 0` の関節ごとに `<velocity>` アクチュエータ（`kv`．`mujoco_ros2_control` は `general` をeffort専用として読むため），URDFの `<mimic>` は solref 0.004 の `<equality><joint>`（PhysXと同じく剛．従動関節にはアクチュエータを付けません．自身の目標を保持するサーボは結合と競合するため），`<compiler angle="radian">`，`home` キーフレーム（`qpos` は初期姿勢で浮遊ベースは記述されたルート位置，`ctrl` は位置目標）．
- **グリッパーのパッド:** 設定の `pad_joints`（正規表現）が動かすリンクとその子のコライダーは，硬い接触（solref 0.004，`PAD_CONTACT`）とねじり摩擦（condim 4，0.02 m，`PAD_TORSION`）をもつ．USDでも同じ0.02 mをPhysXの最小ねじりパッチ半径として与える（`isaac_wrappers.apply_pad_torsion`，インスタンス化されたコライダーは解除）．これがないと2枚のパッドで挟んだ缶が把持軸まわりに回る．
- **指のストッパー:** `pad_joints` に一致するヒンジ関節（スライドは除く）は URDF の可動範囲より 0.02 rad 内側で，硬いリミット（solreflimit 0.002，`FINGER_STOP_*`）で止まる．ros2_control のリミッター（`enforce_command_limits`）は関節が URDF の限界を越えて計測されるとコントローラーを無効にする．MuJoCo の柔らかいリミットは速い指の動きで限界を越えるが，PhysX は越えない．
- **カメラ:** ディスクリプタのカメラごとに，その名前の `<camera>` をオプティカルフレームのボディ（なければ最も近い剛体の祖先に，USDから求めた相対姿勢で）に置き，X軸まわりに180度回転させます（MuJoCoは+Yを上として-Z方向を向くため）．`fovy` = 2 atan(`vertical_aperture` / 2 `focal_length`)，`resolution` はディスクリプタの画像サイズです．
- **LiDAR:** ディスクリプタのLiDARごとに，レーザーフレーム（原点と姿勢．そのボディまたは最も近い剛体の祖先上）にその名前のsiteを作り，上流の `mujoco.plugin.lidar` 拡張（[mujoco_3d_lidar](https://github.com/ros-controls/mujoco_3d_lidar)，`ros-jazzy-mujoco-3d-lidar`）のインスタンスを `<extension>` に，そのsite上の `<sensor><plugin objtype="site">` と `<custom><numeric name="<lidar>_scan" data="angle_min angle_max angle_increment range_min range_max">` を出力します．`sensors.<lidar>.mujoco: {angle_min, angle_max, angle_increment, range_min, range_max, update_rate, rangefinders}` で既定値（±2.25 rad，0.25度，0.02〜30 m，10 Hz）を上書きできます．プラグインの光線数は N = round(span / angle_increment) + 1（既定値で1032）です．`rangefinders: true` にすると，代わりに従来の `<lidar>-<i>` siteの扇と `RangefinderLidarPlugin` 用の `<rangefinder>` センサーを出力します（物理ステップごとに1光線あたり約10 us）．プラグインライブラリのない素の `mujoco` ではファイルを読み込めないため，`tests/check_mjcf.py` はプラグイン要素を除去します（`utils.mjcf_export.strip_plugins`）．
- **MuJoCo専用の設定:** `mjcf.option: {<属性>: <値>}` で `<option>` の属性を，`mjcf.joints: {<関節>: {<属性>: <値>}}` で指定した関節の属性を設定します．USDは変わりません．SOBIT LIGHTは楕円錐で `impratio` 10 を使います（ないと把持した缶が手から少しずつ抜けます）．SOBIT LIGHTの駆動輪には `armature` 0.01 kg m^2（ギアードモータのロータ慣性）を与えています．ないと発進のたびに車輪サーボの反トルクで車体が持ち上がりました．
- **摩擦のないコライダー:** MuJoCoは接触に2つのジオメトリのうち大きい方の摩擦を使うため，`mu1` 0 のリンク（駆動輪の隣で床に接するSOBIT LIGHTのキャスター球）は床の摩擦で固定され，車輪が空転してしまいます．そのようなコライダーには `priority="1"` と `condim="1"` を設定し，USDの `min` 結合モードと同じく接触を摩擦なしにします．
- **LiDARの自己検出:** プラグインはsiteの原点から光線を飛ばし，どのボディも除外しません．そのため，LiDARに剛体結合されたジオメトリのうち，原点を囲むもの（原点からの光線が26方向（軸・辺・対角）すべてで当たるもの）や `range_min` 以内にあるもの（ハウジングのメッシュやカバーのコライダー）は `rgba` のアルファを0にし，光線から無視されるようにします．コライダーは衝突したままですが，描画されるもの（"hidden for the lidar" として表示）はカメラ画像からも消えます．スキャナ周りの開いた構造（SOBIT LIGHTのフレームの脚）は実機のセンサーと同じく表示されたままスキャンに映ります．上流に光線の開始オフセットのオプションがあれば不要になります．
- **床:** 地面は出力しません．利用側で追加してください（単体テスト用に `--ground` で残せます）．出力時は地面ありでモデルを構築するため，Newtonが生成する衝突マスクは既定の床や物体（`contype=conaffinity=1`）とは接触し，ロボット自身とは接触しません（USDと同じく自己衝突なし）．地面なしで構築すると全ジオメトリが `contype=conaffinity=0` になります．
- **見た目:** visualジオメトリはgroup 1で，USDでバインドされたマテリアルの `diffuseColor` から `rgba` を設定します（`GeomSubset` のバインドを含む）．コライダーはgroup 3（ビューアでは既定で非表示）．テクスチャは引き継ぎません．
- **メッシュはインライン**（XML内の `vertex`/`face`）のため，ファイル単体で完結しますがサイズが大きくなります: SOBIT HOMEで約54 MB，SOBIT LIGHTで約27 MB．
- **MuJoCoのバージョン:** MuJoCo 3.0.0，3.8.1，3.12で読み込めることを確認済みです．

`tests/check_mjcf.py` は出力したファイルを素のMuJoCoで検証します．
```sh
$ python3 tests/check_mjcf.py --robot sobit_home [--usd FILE] [--mjcf FILE]
```
USDの関節とドライブに対する `nq`/`nv`/`nu` の数と関節名，`utils.drive_gains` に対するアクチュエータゲイン（SI，1%以内）とURDFのeffortに対する力の範囲，URDFに対するmimic等式拘束（硬さと，従動関節にアクチュエータがないこと），`pad_joints` の接触と指のストッパー（設定に `pad_joints` がある場合），位置サーボの ω·dt ≤ 0.7（1 ms），`home` キーフレームが初期姿勢と一致すること，床の上で `home` から2秒間の保持（床がなければ追加．全関節0.02 rad以内，ベース0.02 m以内），visualジオメトリの `rgba` とコライダーのgroup 3を確認します．`passed/total` を表示し，失敗があれば非ゼロで終了します．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


### Isaac Lab

`lab/` は変換したロボットを[Isaac Lab](https://github.com/isaac-sim/IsaacLab) 3.0上のPhysXまたはNewton（MuJoCo-Warp）で，必要ならワールドUSDの中で動かします．姿勢保持・追従のテストとしても使えます．必要なもの: Isaac Lab 3.0のチェックアウトとそのuv venv（`isaaclab_physx`，`isaaclab_newton`，`isaaclab_tasks`），`robot_descriptor` をもつ設定YAML，変換済みの `files_path.usd`．

```sh
$ cd <IsaacLab>
$ export SOBITS_ROBOT_DESCRIPTOR_PATH=/path/to/sobit_home_description/config:/path/to/sobit_light_description/config
$ uv run --no-sync python /path/to/urdf2usd_ros/lab/run.py --robot sobit_home [--backend physx|newton] \
    [--world WORLD.usda] [--spawn X Y Z YAW_DEG] [--num-envs N] [--hold] [--wave] [--wave-group NAME] \
    [--steps N] [--keep-open] [--device cpu|cuda] [--viz kit|newton_gl]
# 例: gz-usdで出力したRoboCup@Homeアリーナ，GUIあり
$ uv run --no-sync python /path/to/urdf2usd_ros/lab/run.py --robot sobit_light --backend newton \
    --world /path/to/sobits_sim_worlds/export/usd/rcw2026_arena.usda --spawn -2.5 -2.5 0.002 90 --hold --wave --viz kit --keep-open
```
`--viz` を付けなければヘッドレスで実行します．フェーズは順に各 `--steps` 環境ステップ（50 Hz，既定250 = 5秒）実行します: `--hold`（既定）は初期姿勢を保持し，`--wave` は1つのグループを `--wave-amp`（0.25）・`--wave-hz`（0.5）で動かして追従誤差を測ります．シミュレーション1秒ごとにルートリンクの高さ，位置制御関節の max |q − q_init|，追従誤差，NaNチェックを表示し，最後に `[lab] SUMMARY {json}` を出力します．NaN，`--max-hold-dev`（0.05）を超える保持偏差，`--max-track-err`（0.05）を超える追従誤差のいずれかで非ゼロ終了します．

- **前処理ファイル**（`lab/prepare.py`．pxrのみで別プロセス実行し，`output/lab/` にキャッシュ）: `output/lab/<robot>/<robot>.usda` はOmniGraph，RTX lidar，IMUのプリムを除き，PhysicsSceneを無効化したロボットUSDです（`/physicsScene` はIsaac Labが持ちます）．`meta.json` には関節，グループ，初期姿勢，ルートのオフセットが入ります．ワールドは `output/lab/worlds/` にオーバーレイレイヤを作ります．入力（USD，URDF，設定，ディスクリプタ，`prepare.py`）が変わると再生成します．中身の確認は `lab/prepare.py --robot NAME [--world W]` で行えます．
- **ディスクリプタから導出するもの:** ディスクリプタのグループ（`joints` + `uncommanded_joints`）と `mobile_base.controllers` の各エントリごとに `ImplicitActuatorCfg` を1つ作ります．関節名は完全一致で，`stiffness`/`damping` はUSDのドライブ値（変換時のゲイン．両バックエンドで同じ値）を使います．どのグループにも属さないUSDの関節（Kachakaの `docking_joint` や車輪など `excluded_joints` の関節）は `excluded` グループとしてUSDのドライブのまま扱います．アクションは `kind: position` のグループ（モバイルベースのコントローラを除く．SOBIT LIGHTのdiff_drive車輪は`wheel_drive`速度グループになります）の関節に対する初期姿勢からの位置オフセットです．`kind: velocity` のグループには速度目標0を与え，それ以外は初期目標を保持します．waveのグループは最初の `ee[].control.group`，なければ最初の位置グループです．スポーン位置は `base_frame` を `--spawn`（既定 `0 0 0.002 0`）に置き，USDから読んだ `base_frame` → ルートリンクのオフセットを加えます（Isaac Labはルートリンクの位置を指定します．SOBIT HOMEでは `base_footprint` の0.27 m上）．
- **初期姿勢:** `utils.initial_pose.initial_pose()` に変換時と同じ関節リミットでのクランプを適用した値，つまり変換器がUSDに書いた値です．姿勢にない関節はUSDのドライブ目標，速度制御関節は0から始まります．USDのドライブ目標と異なる場合は注意を表示します（再変換してください）．
- **バックエンド:** `--backend physx` は `isaacsim_physx` プリセット（Kit PhysX），`--backend newton` は `newton_mjwarp` プリセット（MuJoCo-Warp，`implicitfast`，pyramidal cone，接触容量 `--nconmax 4096` / `--njmax 16384`．約650接触の家具ありアリーナに合わせた値）を選びます．環境はDirectワークフローの環境（`lab/env.py`，`LabEnvCfg.setup(robot_meta, world_meta, spawn)`）で，プリセットは `isaaclab_tasks.utils.hydra.resolve_presets` で解決します．
- **ワールドの回避策**（gz-usdで出力したワールド向け．それぞれ `lab/prepare.py` の個別の手順で，実行開始時に一覧表示します）: ワールド自身のPhysicsSceneを無効化（常に）．マテリアルの摩擦係数を `--max-friction` にクランプ（Newtonでは既定1.0，PhysXでは無効．μ = 50/100のようなGazebo ODEの値ではMuJoCo-Warpの接触が張り付きます）．固定ジョイントだけで結合された自由な複数ボディのモデル（かごなど）には，Newtonでは `ArticulationRootAPI` を付与（ないとNewtonのインポータが受け付けません）．Newtonで `--num-envs > 1` のときはワールドを環境ごとに複製し（`--world-per-env` で強制），間隔はワールドのxy範囲 + 1 mです（Newtonのグローバルワールドはボディを持てないため）．`--world` がなければ地面を使います．

`tests/check_lab.py` はロボット × バックエンドのすべての組み合わせを `--hold --wave` で別プロセス実行し，表を表示します（ログは `output/lab/check/`）．`--vram-limit-mib` を超えるGPUメモリ使用でその実行を停止します．
```sh
$ uv run --no-sync python /path/to/urdf2usd_ros/tests/check_lab.py --robots sobit_home sobit_light \
    --world /path/to/rcw2026_arena.usda --spawn -2.5 -2.5 0.002 90 [--backends physx newton] [--device cpu]
```
RTX 3080 Ti（PhysXはGPU），各1環境で4実行に約100秒かかります．RCW2026アリーナ（`--spawn -2.5 -2.5 0.002 90`，保持5秒 + wave 5秒．hold = 位置制御関節の max |q − q_init| [rad または m]，track = 0.5秒以降のwave追従誤差の最大値）での結果:

| robot | backend | hold | track | ルートリンク z 終了時 [m] | env steps/s |
|---|---|---|---|---|---|
| sobit_home | physx | 0.0145 | 0.0221 | 0.2714 | 15 |
| sobit_home | newton | 0.0158 | 0.0201 | 0.2711 | 209 |
| sobit_light | physx | 0.0105 | 0.0248 | 0.0000 | 23 |
| sobit_light | newton | 0.0104 | 0.0222 | 0.0000 | 240 |

地面のみの場合と，Newtonで `--num-envs 2`（環境ごとのアリーナ）の場合も，SOBIT HOMEの値は2e-4以内で一致します．

既知の問題:
- **GPUを共有するとGPU PhysXが遅い:** デスクトップや他のGPU処理と同じカードでは，GPU PhysXでSOBIT HOMEが約15 env steps/s（実時間の0.3倍）でした．`--device cpu` ではPhysXが140〜170 env steps/sで同じ結果になります．NewtonはGPUで約200 steps/sです．
- **steps/s** は最初のシミュレーション1秒（ウォームアップ，NewtonのCUDAグラフ取得）を含みません．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


### ロボット側の既知の問題

- **質量のない親リンク下の固定ジョイント:** 自動的に処理されます（上記の`import.fix_massless_parents`を参照）．無効にする場合は，このようなジョイントの親を慣性を持つ最も近いリンクに変更する（originも調整），または親リンクにinertialを追加してください．そうしないと子リンクはワールドに固定された別のアーティキュレーションルートになります．
- **TFに含まれない質量のないフレーム:** 質量のないフレームはアーティキュレーションに含まれないため，生成されたTFグラフはこれらを配信しません．`robot_state_publisher`を併用する（ROSの通常構成）か，静的変換を追加してください．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


<!-- MILESTONE -->
## マイルストーン

- [ ] 複数のモバイルベースコントローラのサポート
- [ ] スワーブ駆動ベースのサポート（差動コントローラのグラフは適用不可．`mobile_base`は無効のままにする）（TODO `swerve`）
- [ ] YAMLパラメータの最小化（URDFからの自動検出）
- [ ] TF Staticトピックの配信
- [ ] カスタムQoS設定のサポート
- [ ] TF名前空間（Namespace）のサポート
- [x] 差動ドライブコントローラ（Differential Drive Controller）のサポート
- [x] ROS 2 Bridgeの自動統合
- [x] Isaac Sim 6.0 / 6.1への対応

現時点のバグや新規機能の依頼を確認するために[Issueページ][issues-url] をご覧ください．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


<!-- ACKNOWLEDGMENTS -->
## 参考文献

* [Isaac Sim Documentation](https://docs.isaacsim.omniverse.nvidia.com/latest/index.html)
* [Extension: URDF Importer](https://docs.isaacsim.omniverse.nvidia.com/6.0.0/py/source/extensions/isaacsim.asset.importer.urdf/docs/index.html)
* [API: UsdGeomCamera](https://docs.omniverse.nvidia.com/kit/docs/usdrt.scenegraph/7.6.2/api/classusdrt_1_1_usd_geom_camera.html)
* [Sensor: PhysX SDK Lidar](https://docs.isaacsim.omniverse.nvidia.com/6.0.0/sensors/isaacsim_sensors_physx_lidar.html)
* [Sensor: RTX Lidar](https://docs.isaacsim.omniverse.nvidia.com/6.0.0/sensors/isaacsim_sensors_rtx_lidar.html)
* [Sensor: IMU](https://docs.isaacsim.omniverse.nvidia.com/6.0.0/sensors/isaacsim_sensors_physics_imu.html)
* [Extension: ROS 2 Bridge](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/py/source/extensions/isaacsim.ros2.bridge/docs/index.html)
* [Extension: Physics Sensor Simulation](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/py/source/extensions/isaacsim.sensors.physics/docs/index.html)
* [Extension: Wheeled Robots](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/py/source/extensions/isaacsim.robot.wheeled_robots/docs/index.html)
* [Extension: Core OmniGraph Nodes](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/py/source/extensions/isaacsim.core.nodes/docs/index.html)
* [Concept: Action Graph](https://docs.omniverse.nvidia.com/kit/docs/omni.graph.docs/latest/concepts/ActionGraph.html)
* [Reference: OmniGraph Nodes](https://docs.omniverse.nvidia.com/kit/docs/omni.graph.nodes_core/latest/Overview.html)
* [URDF Specification](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/URDF/URDF-Main.html)
* [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/index.html)
* [ROS 2 Control](https://control.ros.org/jazzy/index.html)

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>



<!-- MARKDOWN LINKS & IMAGES -->
<!-- https://www.markdownguide.org/basic-syntax/#reference-style-links -->
[contributors-shield]: https://img.shields.io/github/contributors/TeamSOBITS/urdf2usd_ros.svg?style=for-the-badge
[contributors-url]: https://github.com/TeamSOBITS/urdf2usd_ros/graphs/contributors
[forks-shield]: https://img.shields.io/github/forks/TeamSOBITS/urdf2usd_ros.svg?style=for-the-badge
[forks-url]: https://github.com/TeamSOBITS/urdf2usd_ros/network/members
[stars-shield]: https://img.shields.io/github/stars/TeamSOBITS/urdf2usd_ros.svg?style=for-the-badge
[stars-url]: https://github.com/TeamSOBITS/urdf2usd_ros/stargazers
[issues-shield]: https://img.shields.io/github/issues/TeamSOBITS/urdf2usd_ros.svg?style=for-the-badge
[issues-url]: https://github.com/TeamSOBITS/urdf2usd_ros/issues
[license-shield]: https://img.shields.io/github/license/TeamSOBITS/urdf2usd_ros.svg?style=for-the-badge
[license-url]: LICENSE
