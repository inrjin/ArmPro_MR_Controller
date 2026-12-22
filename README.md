# ArmPro MR Controller

日本語 | [한국어](README.ko.md)

**Meta Quest 3 のハンドトラッキングによるロボットアームの MR 操作インターフェース**

ArmPro MR Controller は、MR（複合現実）空間に表示した **Hiwonder ArmPi Pro** の仮想モデルを使い、ロボットアームを操作する Unity アプリケーションです。関節を一つずつ回す方式と、手先の目標位置を指定する方式を、同じモデル上に実装しています。ハンドトラッキングとコントローラーの両方に対応します。

本プロジェクトでは、**操作者が個々の関節の動きを直接指定する方法と、手先の位置からロボット側に関節角の計算を任せる方法** の違いに着目しています。

## アームの操作方式

| | 関節直接操作（Joint Direct） | 手先操作（Cartesian） |
| :--- | :--- | :--- |
| 入力 | 仮想モデルの関節ハンドルをつかんで回す | 仮想の手先をつかんで移動・傾ける |
| 指示する対象 | Q1〜Q4 のうち選択した関節の角度 | 手先の XYZ 座標とピッチ |
| 制御 | 関節角を指定し、他の関節の目標角を維持 | ロボット側で逆運動学（IK）により関節角を計算 |
| 操作者の役割 | 関節ごとの動きを調整 | 手先を動かしたい位置・方向を指示 |

### 関節直接操作

仮想アームの Q1〜Q4 の関節ハンドルをつかみ、手またはコントローラーの回転から関節軸まわりの回転成分を取り出します。選択した関節の目標角を変更し、その他の関節の目標角は維持します。手先位置を経由せず、関節角を直接指定する方式です。

この機能を使用するには、ロボット側の制御・通信ブリッジ双方が対応する関節指令仕様を有効にしている必要があります。未対応時は操作を無効化し、その理由を表示します。

### 手先操作

仮想アームの手先（TCP）をつかみ、つかんだ時点からの手の移動量と傾きによって、目標位置とピッチを指定します。既定の `RobotNearest` モードでは Unity が元の目標を送り、ロボット側が到達可能な目標位置・ピッチへ補正します。6 自由度の姿勢追従ではなく、XYZ とピッチを対象としています。

### 共通操作

- **グリッパー**：独立したハンドルを外側へ引くと開き、内側へ寄せると閉じます。アームの位置・角度の目標は保持されます。
- **車体移動**：StickGrip で前後移動と旋回を指示します。
- **表示位置の調整**：仮想モデル全体を移動するための専用ハンドルを用意し、実機への移動指令と表示位置の操作を分離しています。
- **状態確認**：カメラ映像、ロボットから報告された状態、目標姿勢を画面上で確認できます。

## システム構成

```mermaid
flowchart LR
    U["操作者<br/>手・コントローラー"] --> Q["Meta Quest 3<br/>Unity / MR UI"]
    Q --> J["関節直接操作<br/>目標関節角"]
    Q --> T["手先操作<br/>目標 XYZ・ピッチ"]
    Q --> G["グリッパー・車体操作"]
    J --> B["ROS 2 ロボット側<br/>制御・通信ブリッジ"]
    T --> B
    G --> B
    B --> A["ArmPi Pro"]
    B -->|"報告姿勢・目標・状態"| Q
    A -->|"カメラ映像"| Q
```

| 構成要素 | 技術・役割 |
| :--- | :--- |
| HMD | Meta Quest 3 / ハンドトラッキング・コントローラー |
| MR クライアント | Unity 6（6000.0.62f1）、C#、Meta XR SDK、OpenXR |
| ロボット | Hiwonder ArmPi Pro |
| 制御・状態取得 | UDP Protocol v3、rosbridge（WebSocket）、MJPEG（HTTP） |
| ロボット側 | ROS 2 / C++、関節指令・逆運動学・状態報告 |
| 3D モデル | URDF・STL・STEP をもとにした関節付き表示モデル |

本リポジトリは Unity 側の入力処理、モデル表示、操作モード、通信・状態管理を中心に扱います。ロボット側の制御実装は別のリポジトリです。

## 実装上の工夫

- **入力座標の変換**：表示モデルの座標系や拡大率を考慮し、手の相対移動・回転をロボット側の目標へ変換します。
- **操作の分離**：関節、手先、グリッパー、表示モデルの移動を区別し、一つの操作が意図せず他の操作に切り替わらないようにしています。
- **目標と状態の区別**：送信した元の目標、Unity 側の予測値、ロボットから報告された目標・姿勢を別々に扱います。指令の受理応答（ACK）を実機の到達確認とはみなしません。
- **再開時の状態確認**：操作モードの切り替えや通信・トラッキングの復帰時には、中立入力の確認と新たなつかみ直しを要求し、過去の入力による意図しない再開を抑制します。

## 動作確認と評価

2026 年 11 月 12 日時点の開発記録では、以下のソフトウェア試験と Quest 3 でのインストール・起動を確認しています。

| 検証項目 | 記録された結果 |
| :--- | :--- |
| 独立 C# コアテスト | 345 / 345 件 |
| Unity EditMode | 614 / 614 件 |
| Unity PlayMode | 26 / 26 件 |
| 通信 | ローカル mock との UDP / WebSocket の往復を確認 |
| Quest 3 | Android APK のビルド・署名確認・インストール・起動に成功 |

関節角・手先の目標変換、入力の競合、通信状態、モード切り替えなどを試験しています。関節直接操作と手先操作の比較に向けて、条件・試行結果を JSONL 形式で記録する機能も実装しています。

上記は異なる範囲のソフトウェア試験であり、件数は合算していません。また、Quest 3 での起動確認は、ヘッドセット装着者による操作評価や実機アームの到達精度・把持成功率の検証とは異なります。現行版の実機操作・関節指令の対応状況、グリッパーの実寸校正、物理的な停止性能は別途確認が必要です。操作方式の優劣を示す評価結果は本 README には掲載していません。

- [実装・検証記録（韓国語）](docs/armpi/VALIDATION.md)
- [通信仕様（韓国語）](docs/armpi/PROTOCOL.md)
- [実行手順・mock による接続確認（韓国語）](docs/armpi/RUNBOOK.md)

## 開発環境・セットアップ

1. Git LFS を有効にした環境で本リポジトリをクローンします。
2. Unity Hub で `My project/` を Unity `6000.0.62f1` で開きます。
3. `Assets/Scenes/ArmPiScene.unity` を開いて Play します。初期状態では通信を開始しません。
4. 通信を確認する場合は、[実行手順](docs/armpi/RUNBOOK.md)に従ってローカル mock を別途用意します。
5. Quest 用 APK をビルドする場合は Android を選択し、Unity のメニューから `ArmPi > Build Quest development APK` を実行します。

ロボット側の TCP 制御は [ArmPro_Cpp_ROS2](https://github.com/Ksyear/ArmPro_Cpp_ROS2) の [nearest 対応版](https://github.com/Ksyear/ArmPro_Cpp_ROS2/commit/4ab02adc9cc35542f6b8532dd98c85d92129b36c) を参照しています。関節直接操作には別途対応する制御実装が必要です。実機接続の際は通信仕様・機構設定を確認し、操作者が監視できる環境で利用してください。

## 主な実装ファイル

- [ArmPiJointGrabController.cs](My%20project/Assets/PuppyPi/ArmPi/ArmPiJointGrabController.cs) : 関節の直接操作
- [ArmPiEndEffectorGrabController.cs](My%20project/Assets/PuppyPi/ArmPi/ArmPiEndEffectorGrabController.cs) : 手先位置とピッチの操作
- [ArmPiGripperGrabHandles.cs](My%20project/Assets/PuppyPi/ArmPi/ArmPiGripperGrabHandles.cs) : 独立したグリッパーの操作
- [ArmPiV3Session.cs](My%20project/Assets/PuppyPi/ArmPi/ArmPiV3Session.cs) : 制御セッション・応答管理
- [ArmPiTelemetryClient.cs](My%20project/Assets/PuppyPi/ArmPi/ArmPiTelemetryClient.cs) : ロボット状態の取得
- [ArmPiExperimentLogger.cs](My%20project/Assets/PuppyPi/ArmPi/ArmPiExperimentLogger.cs) : 試行ログの記録

## リポジトリ構成

| パス | 内容 |
| :--- | :--- |
| [`My project/Assets/PuppyPi/ArmPi/`](My%20project/Assets/PuppyPi/ArmPi/) | MR 入力、モデル、制御クライアント |
| [`My project/Assets/Scenes/`](My%20project/Assets/Scenes/) | Unity シーン |
| [`My project/Assets/PuppyPi/Tests/`](My%20project/Assets/PuppyPi/Tests/) | Unity ソフトウェア試験 |
| [`tools/`](tools/) | 3D モデル変換・検証と独立テスト |
| [`docs/armpi/`](docs/armpi/) | 通信仕様、実行手順、検証・設計記録 |
| [`patches/`](patches/) | 別のロボット側作業版に対する関節指令の変更 |

## 関連リポジトリ・アセット

- [ArmPro_Cpp_ROS2](https://github.com/Ksyear/ArmPro_Cpp_ROS2) : ロボット側の ROS 2 実装
- [PuppyPi MR Controller](https://github.com/inrjin/PuppyPi_MR_Controller) : 四足歩行ロボット向けの MR 操縦インターフェース

モデルの出典・変換手順・ライセンス上の注意事項は [ASSET_PIPELINE](docs/armpi/ASSET_PIPELINE.md) と [NOTICE](My%20project/Assets/PuppyPi/ArmPi/NOTICE.txt) を参照してください。表示用のメッシュは、実機の衝突判定や安全性を保証するものではありません。本プロジェクトは Hiwonder の公式製品ではありません。
