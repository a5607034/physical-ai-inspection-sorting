# 再現手順：Ubuntu + ROS 2 Jazzy

この文書は2026年12月31日の実行記録と凍結版のコードを基にした再構築手順である。既存環境で個別工程・統合動作を検証済みだが、公開リポジトリを新規cloneしたクリーン環境からの通し再構築は、公開前に別途検証する。

**このプロジェクトはMock Hardware専用。実機を接続しない。** 既存のROSノードと混ぜない。途中状態の再初期化や自動再試行を避け、異常時は次のコマンドを実行しない。

## 1. ワークスペースとビルド

リポジトリを新しいディレクトリへcloneし、ルートをワークスペースとして使う。既存の `~/ros2_ws` を上書きしない。

```bash
# リポジトリを開いた状態で、ルートから実行
WS="$(pwd -P)"
test -d "$WS/src" || { echo "リポジトリのルートではありません"; exit 1; }
source /opt/ros/jazzy/setup.bash

# ROS 2 Jazzy と colcon / rosdep を導入済みであること。
# rosdep が未初期化なら、初回だけ sudo rosdep init を行う。
rosdep update
rosdep install --from-paths src --ignore-src -r -y --rosdistro jazzy
colcon list
colcon build --packages-up-to my_robot_bringup_arm my_robot_moveit_config my_robot_moveit_cpp \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source "$WS/install/setup.bash"
ros2 pkg executables my_robot_moveit_cpp
```

期待：`arm_pose_test`、`arm_tcp_pose_test`、`arm_cartesian_test`、`arm_lift_test`、`arm_transfer_test`、`arm_place_test`、`arm_retreat_test`、`arm_repick_descent_test`、`arm_repick_lift_test` の9つ。依存パッケージ不足やPython環境の混在はビルドログを確認する。

## 2. 各端末の環境設定

A（ロボット）、B（AI）、C（タスク管理）、必要ならD（記録）の**各端末**でリポジトリルートへ移動し、以下を実施する。

```bash
WS="$(pwd -P)"
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset CYCLONEDDS_URI ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_DISCOVERY_SERVER
L="$WS/src/my_robot_bringup_arm/launch"
```

42は検証時に使用した値。既存開発系が稼働中なら停止するか、全端末で別の未使用ドメインに統一し、別ロボットと接続されていないことを確認する。必要なら `ros2 node list --no-daemon --spin-time 5` で点検する。

## 3. ロボット起動（端末A）

ロボットのros2_control設定が `mock_components/GenericSystem` であることを確認する。ハードウェアプラグインを実機用に変更した環境で実行しない。

```bash
ros2 launch "$L/my_robot.launch.xml"
```

端末Cで状態を確認する。

```bash
ros2 control list_controllers
ros2 topic echo /joint_states sensor_msgs/msg/JointState --qos-reliability best_effort --once
ros2 service list --no-daemon --spin-time 5 | grep -E 'compute_ik|planning_scene|check_state_validity'
```

`arm_controller`、`gripper_controller`、`joint_state_broadcaster` が active。MoveItのサービスが存在すること。現在姿勢・グリッパー開度が意図した状態であることを確認する。

## 4. 初期ワークセル（端末C）

初回起動時、Planning Sceneに付着物・不要な物体がないことを確認する。

```bash
ros2 service call /get_planning_scene moveit_msgs/srv/GetPlanningScene "{components: {components: 20}}"
```

**空の新規シーンでのみ**保存済みワークセルを登録する。YAMLがApplyPlanningScene要求として書かれており、`scene:` が先頭にあることを開いて確認する（構成が異なる場合は中断）。動作途中やトレイ上の部品がある状態に再適用しない。

```bash
ros2 service call /apply_planning_scene moveit_msgs/srv/ApplyPlanningScene \
  "$(cat "$WS/src/my_robot_bringup_arm/config/workcell_scene.yaml")"
ros2 service call /get_planning_scene moveit_msgs/srv/GetPlanningScene "{components: {components: 20}}"
ros2 service call /check_state_validity moveit_msgs/srv/GetStateValidity "{robot_state: {is_diff: true}, group_name: ''}"
```

worldに `work_table`、`part_01`、`inspection_fixture`、`pass_tray`、`review_tray` の5物体があり、test_blockなし、Attachなし。review_tray中心は (0.23, 0.84, 0.21) m。

### 初回の部品準備

タスク管理の開始条件は、**部品が検査治具上、TCPが治具の上方 z=0.38 m、グリッパー開（0.0 m）、Attachなし、元のACM**。RVizとPlanning Sceneの取得結果で確認する。TCPはtool_linkのローカル+Zに60 mmで、下向き姿勢ではtool_link zはTCP z+0.06 mとなる。

保存したシーンが初期のテーブル上（part_01中心 (0.23, 1.00, 0.23) m）なら、以下の既存スキルで **1工程ずつ** 検査治具へ準備する。各launchをまず `execute_motion:=false` で計画し、成功・始点・終点・干渉を確認してからそのコマンドだけ `true` に変えて実行する。実行成功後に次の工程へ進む。全コマンドをまとめて実行しない。

1. 初期部品上方へ接近（グリッパー開）。
   ```bash
   ros2 launch "$L/arm_tcp_pose_test.launch.py" tcp_x:=0.23 tcp_y:=1.00 tcp_z:=0.38 execute_motion:=false use_sim_time:=false
   ```
2. 下降。
   ```bash
   ros2 launch "$L/arm_cartesian_test.launch.py" tcp_z:=0.25 execute_motion:=false use_sim_time:=false
   ```
3. 下降成功後、現在の状態・把持閉動作の干渉を確認する。模擬グリッパーを閉じる（位置指令であり力制御ではない）。
   ```bash
   ros2 action send_goal /gripper_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{trajectory: {joint_names: ['gripper_left_finger_joint'], points: [{positions: [0.019], time_from_start: {sec: 2}}]}}"
   ```
   `SUCCEEDED` と現在関節値を確認する。接触のない状態や不適正な配置で無理に進めない。
4. Planning Sceneでworldの既存部品だけをAttachする。以下の操作はADDの既定値を用いる。
   ```bash
   ros2 service call /apply_planning_scene moveit_msgs/srv/ApplyPlanningScene "
   scene:
     is_diff: true
     robot_state:
       is_diff: true
       attached_collision_objects:
         - link_name: tool_link
           object:
             id: part_01
           touch_links:
             - gripper_left_finger_link
             - gripper_right_finger_link
   "
   ```
   success=True、worldからpart_01が消え、tool_linkに付着したことを確認する。
5. 初期持ち上げ10 mm。
   ```bash
   ros2 launch "$L/arm_lift_test.launch.py" tcp_z:=0.26 execute_motion:=false use_sim_time:=false
   ```
6. 搬送高さまで持ち上げ。
   ```bash
   ros2 launch "$L/arm_lift_test.launch.py" tcp_z:=0.38 execute_motion:=false use_sim_time:=false
   ```
7. 検査治具上へ水平搬送。
   ```bash
   ros2 launch "$L/arm_transfer_test.launch.py" target:=inspection_fixture execute_motion:=false use_sim_time:=false
   ```
8. 設置の接近と最終設置（別々に計画・実行・確認）。
   ```bash
   ros2 launch "$L/arm_place_test.launch.py" target:=inspection_fixture stage:=approach execute_motion:=false use_sim_time:=false
   ```
   ```bash
   ros2 launch "$L/arm_place_test.launch.py" target:=inspection_fixture stage:=place execute_motion:=false use_sim_time:=false
   ```
   place実行後、部品がworldに復帰し、治具上に載り、ACMが元に戻ったことを確認。
9. グリッパーを開き、成功確認後に退避する。
   ```bash
   ros2 action send_goal /gripper_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{trajectory: {joint_names: ['gripper_left_finger_joint'], points: [{positions: [0.0], time_from_start: {sec: 2}}]}}"
   ```
   ```bash
   ros2 launch "$L/arm_retreat_test.launch.py" target:=inspection_fixture tcp_z:=0.38 execute_motion:=false use_sim_time:=false
   ```

各Cartesianスキルではfraction=1.0、全サンプル状態valid、終了マーカーを確認する。ACM関連の異常終了で復元ファイルが表示された場合は、次工程を実行せず、復元と現状確認を行う。これは個別実績に基づく初回準備手順で、クリーン環境からの通し試験は未確認。

すでにトレイ上に部品があり、アームがその上方に退避・開状態、Attachなしなら、後述の明示的resetで治具へ返却する。途中状態ではresetを行わない。

## 5. AI判断ノード（端末B）

自分のAPIキーを非表示入力する。キーをREADME、履歴、Git、ログ、画面キャプチャに載せない。

```bash
read -rsp "OpenAI API key: " OPENAI_API_KEY; echo
export OPENAI_API_KEY
export LLM_MODEL=gpt-6-luna
mkdir -p data
/usr/bin/python3 tools/inspection_ai_node.py --ros-args \
  -p mode:=llm -p model:="$LLM_MODEL" -p timeout_sec:=10.0 \
  -p log_path:="$WS/data/inspection_ros_$(date +%Y%m%d_%H%M%S).jsonl"
```

`READY: mode=llm`、`DRY RUN ONLY` を確認。AIノード単体は動作要求を送らない。APIが不足・使用不能なら動作実演を中断する。別モデルを利用する場合はモデル設定・タスクマネージャーの期待値・評価を明示的に変更する（この基準性能とは比較できない）。

端末Cで確認：

```bash
ros2 topic info /inspection/request --verbose --no-daemon --spin-time 5
ros2 topic info /inspection/decision --verbose --no-daemon --spin-time 5
```

要求topicにAIノードの購読、判断topicにAIノードのpublisherが存在し、AIノードが1つであること。

## 6. 仕分け実演（端末C）

開始条件を満たした場合に、まず実行許可なしでCの判断を確認する。

```bash
/usr/bin/python3 tools/inspection_task_manager.py --workspace "$WS" sort \
  --memo "傷に見えたが拭いたら消えた。"
```

PREVIEW_OK、target=pass_tray、motion_requested=false を期待する。プレビューと実行は別推論となる。

次はMock環境で実行を許可する。必ず一つずつ実行して、期待結果を確認する。

### C（合格）

```bash
/usr/bin/python3 tools/inspection_task_manager.py --workspace "$WS" sort \
  --memo "傷に見えたが拭いたら消えた。" --execute-motion
```

期待：SUCCESS、pass_tray、10工程完了。確認後、治具へ返却する。

```bash
/usr/bin/python3 tools/inspection_task_manager.py --workspace "$WS" reset \
  --source pass_tray --execute-motion
```

### R（要再検査）

返却SUCCESS後：

```bash
/usr/bin/python3 tools/inspection_task_manager.py --workspace "$WS" sort \
  --memo "異常なしと記載したが撤回。清掃しても細い痕が残る。" --execute-motion
```

期待：SUCCESS、review_tray、10工程完了。確認後、治具へ返却。

```bash
/usr/bin/python3 tools/inspection_task_manager.py --workspace "$WS" reset \
  --source review_tray --execute-motion
```

### U（判断保留）

返却SUCCESS後：

```bash
/usr/bin/python3 tools/inspection_task_manager.py --workspace "$WS" sort \
  --memo "清掃後の状態は未確認。" --execute-motion
```

期待：HOLD、target=null、motion_requested=false、completed_steps=[]。RVizでも部品が治具上に残ることを確認する。

APIエラー、タイムアウト、計画失敗などのERROR時は次へ進まない。付着・関節状態・ACM・ログを確認する。実行途中の失敗時に機械的な再試行はしない。

## 7. 評価・記録

### 7.1 オフライン自己テスト

READMEの4つの `--self-test` を実施（API・ROS・動作不要）。

### 7.2 AI比較

APIキーを非表示入力した端末で計測。48ケース分のAPI呼出しを伴う。記録用の新しい名前を指定する。

```bash
OUTPUT="data/inspection_test_$(date +%Y%m%d_%H%M%S).jsonl"
/usr/bin/python3 tools/inspection_ai_test.py \
  --cases data/InspectionCases.jsonl --split test --mode compare \
  --model gpt-6-luna --output "$OUTPUT"
/usr/bin/python3 tools/inspection_ai_test.py \
  --evaluate "$OUTPUT" --labels data/InspectionCases.jsonl --split test
```

公開版に `data/evaluation_summary/classification_test.jsonl` がある場合は、元のAPIキー不要でその匿名化予測を再採点できる。

```bash
/usr/bin/python3 tools/inspection_ai_test.py \
  --evaluate data/evaluation_summary/classification_test.jsonl \
  --labels data/InspectionCases.jsonl --split test
```

ファイルがない場合は、保存済みの集計値を参照する。モデルによる再推論結果は元の評価と完全に一致するとは限らない。

### 7.3 統合動作のログ集計

C/R/Uの実行ログを生成した後に実行する。データディレクトリ内の全対象ログを集計するため、基準試験と新しい撮影ログを混ぜない。

```bash
/usr/bin/python3 tools/inspection_evaluation.py --data-dir "$WS/data"
```

API呼出し・動作指令は行わない。`data/inspection_evaluation/<実行日時>/` にJSONとCSVが生成される。

### 7.4 rosbag2（端末D）

recordを先に開始し、AI要求・判断の購読が確立したことを確認してから別端末で仕分けを行う。

```bash
mkdir -p data/rosbag
BAG_PATH="data/rosbag/inspection_demo_$(date +%Y%m%d_%H%M%S)"
ros2 bag record --include-unpublished-topics \
  --qos-profile-overrides-path "$WS/data/rosbag/inspection_qos.yaml" \
  -o "$BAG_PATH" --topics /inspection/request /inspection/decision \
  /joint_states /tf /tf_static /monitored_planning_scene
# 実行終了後 Ctrl+C
ros2 bag info "$BAG_PATH"
```

6トピック、とくにrequest/decisionとPlanning SceneのCountが0でないことを確認する。動作制御・AIノードが動いているROSグラフにbagを再生しない。

## 8. よくある問題

| 症状 | 確認 |
|---|---|
| node listが空、AI discovery timeout | 全端末でROS_DOMAIN_ID、RMW、discovery設定を統一。重複AIノードを停止 |
| Required MoveIt service not available | move_groupの起動、サービス一覧を確認 |
| Missing workcell object | 現在のシーンを調査。Attach中や途中状態で初期YAMLを再適用しない |
| API 429 / quota / timeout | API契約・設定を確認。動作を開始しない |
| Cartesian fraction < 1 | 実行禁止。配置・姿勢・衝突・IKを確認。衝突検証を無効化して実行しない |
| 物体と台の微小接触 | 既存スキルの支持面許可・ACM復元処理を使用。全面的な衝突無効化は禁止 |
| RVizでアームが二重表示 | 表示設定を調整（Start/Goal/Planned Pathなど）。ロボットモデルとPlanning Sceneを残す |
| rosbagでAI topic Count=0 | QoS YAMLのパスと内容、購読確立、同一ROS環境を確認 |

## 9. 公開前チェック

- クリーンビルド、自己テスト、C/R/U・resetをMock Hardwareで確認。
- APIキー、個人名、所属、メールアドレス、PCの絶対パス、録画の個人情報を除く。
- コース教材、第三者コード・画像等は公開許諾とライセンスを確認。自作内容のみを公開し、必要な第三者のライセンス・著作権通知は維持する。
- 動画を投稿したらREADMEにURLを追記し、GitHubをpublicに設定してから匿名閲覧で確認する。
