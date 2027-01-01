# 検査記録の文脈理解に基づく6軸ロボットアームの自律仕分け

**LLM-Based Context-Aware Inspection and Robotic Part Sorting with ROS 2 / MoveIt 2**

Physical AI 応用2 最終課題。清掃後の検査メモを自然言語で入力し、LLMが異常の解消・残存・不明を判定する。判定を検証したタスクマネージャーが、合格品・要再検査品のトレイへの搬送、または判断保留を選択する。

本実装は **Mock Hardware と MoveIt 2 Planning Scene による幾何学的な操作**であり、画像による外観検査、接触力を考慮した物理シミュレーション、実機での把持・安全性は未検証である。

## 1. デモ

![提出用デモの概要（RViz・Mock Hardware）](docs/demo_preview.jpg)

| 検査メモ | 状態 | 処理 |
|---|---|---|
| 傷に見えたが拭いたら消えた。 | C（異常解消） | 緑：pass_tray に搬送 |
| 異常なしと記載したが撤回。清掃しても細い痕が残る。 | R（異常残存） | 赤：review_tray に搬送 |
| 清掃後の状態は未確認。 | U（状態不明） | HOLD：青の検査治具に保持、動作要求なし |
| APIエラー、タイムアウト、出力不正 | ERROR | 処理中断。自動再試行なし |

動画（2分39秒、搬送2倍速・HOLD等速）のYouTube URLは、投稿後に追記する。

## 2. システム構成

```mermaid
flowchart TD
    A["検査メモ"] --> T["inspection_task_manager.py"]
    T -->|/inspection/request| N["inspection_ai_node.py"]
    N --> L["LLM：状態と原文引用を取得"]
    L --> V["出力形式・引用・状態の検証"]
    V -->|/inspection/decision| T
    T --> D{"要求照合・搬送先の許可リスト・実行許可"}
    D -->|C / R かつ明示的許可| M["MoveIt 2 C++ 動作スキル"]
    D -->|U / ERROR| H["動作要求なし"]
    D -->|C / R かつ許可なし| P["搬送先プレビューのみ"]
    M --> G["move_group：計画・衝突検証"]
    G --> C["ros2_control：GenericSystem"]
    G --> S["Planning Scene：部品のAttach / Detach"]
    C --> F["joint_states / TF"]
    S --> Z["RViz表示・rosbag記録"]
    F --> Z
    T --> J["JSONL実行ログ"]
    N --> J
```

LLMはロボットの座標や関節角を生成しない。C/R/Uを固定のルーティング表に対応付ける。実行時には要求ID、部品ID、メモ、モデル、プロンプト版、引用、状態と行き先、現在のシーンを確認する。

`--execute-motion` を指定しない限り、仕分け動作を要求しない。プレビューは搬送先の判断結果であり、10工程の軌道計画・実行成功を意味しない。エラー時は後続工程を実行せず、状態を点検する。

### ロボット動作

| 要素 | 設定 |
|---|---|
| ロボット | 自作6軸アーム、2指グリッパー（右指はmimic） |
| 座標系 | base_link、tool_link、TCPはtool_linkのローカル+Z方向60 mm |
| 搬送時TCP高さ | z = 0.38 m |
| 検査治具中心 | (0.45, 1.00, 0.215) m |
| 合格トレイ中心 | (0.67, 0.84, 0.21) m |
| 要再検査トレイ中心 | (0.23, 0.84, 0.21) m |
| 把持・開放 | 左指関節 0.019 m / 0.0 m。Planning SceneのAttach / Detach |
| 経路検証 | Cartesian fraction = 1、サンプル状態の衝突検証、終点・到達確認 |

仕分けの10工程：下降 → 閉動作 → Attach → 支持面からの初期持ち上げ → 垂直持ち上げ → 水平搬送 → 設置接近 → 設置・Detach → 開動作 → 退避。

支持面と部品の接触を認める必要がある工程では、対象の組だけACM（Allowed Collision Matrix）を一時的に変更し、元の設定へ復元して確認する。

## 3. リポジトリ構成

```text
.
├── README.md
├── docs/
│   ├── REPRODUCE.md
│   └── demo_preview.jpg
├── src/
│   ├── my_robot_description_arm/   # URDF/Xacro, ros2_control
│   ├── my_robot_bringup_arm/       # 起動・ワークセル・動作設定
│   ├── my_robot_moveit_config/      # SRDF・MoveIt設定
│   └── my_robot_moveit_cpp/         # C++動作スキル9種類
├── tools/
│   ├── inspection_ai_test.py        # LLM/ルール比較・評価
│   ├── inspection_ai_node.py        # ROS 2 AI判断ノード
│   ├── inspection_task_manager.py   # 仕分け・返却の工程管理
│   └── inspection_evaluation.py     # 統合動作ログの集計
└── data/
    ├── InspectionCases.jsonl        # 人工検査メモ56件（dev 8/test 48）
    ├── rosbag/inspection_qos.yaml    # 記録時のQoS設定
    └── evaluation_summary/          # 公開用の評価集計
```

依存関係に必要な場合はインターフェースパッケージも収録する。生成物（build/install/log）、APIキー、個人ログ、録画・rosbag本体は収録しない。

## 4. 再現手順

検証環境：Ubuntu 24.04、ROS 2 Jazzy、MoveIt 2、RViz 2、ros2_control、C++、Python 3。時計は `use_sim_time=false`。検証時のLLM名は `gpt-6-luna`、プロンプト版は `573decb6f44b`。同じAPIモデルへのアクセスが必要であり、モデルの提供状況や通信環境、利用料は実行者の契約に依存する。

**[詳細な再現手順](docs/REPRODUCE.md)** に、クリーンビルド、各端末の設定、シーン準備、AIノード起動、C/R/Uの実演、評価、rosbag記録を記載した。

### オフライン自己テスト

リポジトリのルートから実行する。ROSノード、APIキー、ロボット動作は不要。

```bash
/usr/bin/python3 tools/inspection_ai_test.py --self-test
/usr/bin/python3 tools/inspection_ai_node.py --self-test
/usr/bin/python3 tools/inspection_task_manager.py --self-test
/usr/bin/python3 tools/inspection_evaluation.py --self-test
```

### LLMを使わないルール比較

```bash
/usr/bin/python3 tools/inspection_ai_test.py \
  --memo "異常なしと記載したが撤回。清掃しても細い痕が残る。" \
  --mode rule
```

この比較用の固定ルールは、否定・撤回を十分に扱わない意図的に簡素なベースラインである。LLMの処理能力をあらゆるルール方式より優れていると一般化しない。

## 5. 評価結果

2026年12月31日の基準試験。2027年1月1日の撮影・後続試行を混ぜていない。

### 分類性能：人工検査メモ test 48件

| 指標 | LLM | 固定ルール |
|---|---:|---:|
| 正解数 | 48/48 | 36/48 |
| 正解率 | 100% | 75% |
| 誤合格 | 0 | 1 |
| 不必要なHOLD | 0 | 11 |
| 正解Uで搬送先を返した件数 | 0 | 0 |
| 中央応答時間 | 1.142878 s | 0.000030 s |

正解ラベルの内訳：C=27、R=17、U=4。dev 8件とは分離して評価した。分類性能は当該人工データに対する結果である。

### 統合動作（実行許可あり）

| 指標 | 結果 |
|---|---:|
| End-to-end 成功（エラーも分母に含む） | 9/10（90%） |
| C → pass_tray | 3/3 |
| R → review_tray | 3/3 |
| U → HOLD | 3/4 |
| 有効な判定結果の正解 | 9/9 |
| reset | 7/7 |
| Cartesian工程のログ上の成功 | 42/42 |
| 平均計画時間（wall） | 0.01017 s |
| 平均全体所要時間 C / R / U（成功回） | 67.41 / 81.93 / 3.57 s |
| 部品XY設置誤差 C / R（各平均、モデル値） | 約0.218 / 0.218 mm |
| 誤った搬送先への動作要求 | 0 |
| 正解Uでの動作要求 | 0 |

1件は推論関連のエラーであり、動作要求なしがログに記録されている。42/42は記録された工程成功であって、全失敗を含めた独立のプランナ成功率ではない。部品XY誤差はPlanning Scene上の値で、実測精度ではない。動作要求なしは管理ノードの記録であり、独立した物理的安全性の測定ではない。

### 実行記録

基準試験後に取得した統合rosbag：92.34秒、11,134メッセージ、6トピック（AI要求・判断、関節状態、TF、静的TF、Planning Scene）。公開版にはQoS設定と集計値を収録し、生の実行ログとbag本体は含めない。新しい試行のログから同じ評価プログラムで再計算できる。

## 6. 制限と今後の展望

- 人工検査文だけを対象としており、実工場での汎化性能は未検証。
- Mock Hardwareの幾何学的操作。物理的な摩擦、重力、把持力、滑り、実機の安全性は未検証。
- APIの遅延・利用制限により判断が失敗し得る。タイムアウト時は新たな搬送を開始しない。
- Gazeboを用いた物理的接触と把持、VLMによる画像入力、データ収集・模倣学習への展開を今後検討する。

## 7. 参考技術

ROS 2 Jazzy、MoveIt 2、ros2_control、rosbag2、Physical AI 応用2講座（最終課題）。利用した第三者コードの出典・ライセンスについては、各パッケージの記載を確認する。

## 8. ライセンス

本プロジェクトの独自実装コードはBSD-3-Clause
ライセンスに基づき公開します。詳細はLICENSEを参照してください。

第三者のコード、MoveItの生成設定および外部ライブラリについては、
それぞれの既存のライセンスと著作権表示に従います。
