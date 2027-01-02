# LeWM-SO101

## Physical AI 2026 応用編2 最終課題

### 世界モデル LeWM による動作計画の異機種ロボット SO-101 への転移

**Cross-Embodiment Transfer of World Model Planning from LeWM to SO-101**

![Status](https://img.shields.io/badge/Status-Work%20in%20Progress-orange)
![Python](https://img.shields.io/badge/Python-3.10-blue)
![Simulation](https://img.shields.io/badge/Simulation-MuJoCo-green)
![Robot](https://img.shields.io/badge/Robot-SO--101-red)
![License](https://img.shields.io/badge/License-MIT-yellow)

> **STEP10 実機評価までの記録 — 2026/12/29**
>
> **STEP01〜06をEC2で再現しました。** SO-101はMuJoCo上で一辺50 mmのCubeを持ち上げ、保持終了時の上昇量は39.98 mmでした。
> 公開用環境ではSTEP01でUR5eがCubeを233.08 mm持ち上げました。STEP02で保存指令を再生すると、全50フレームで手先とCubeの位置が各保存軌道と一致しました。
> STEP07では実機のID6を無負荷で計測しました。開閉37点から求めた50 mm相当の読取値は、開く方向で約25.15ポイント、閉じる方向で約25.36ポイントです。
>
> **実機結果**　LeWM由来のXZ軌道とスクリプトによる把持動作をSO-101に移し、Trial002でCubeの持ち上げを確認しました。同じ指令で空振りも発生し、持ち上げ後のトルクOFF時にはID6の過負荷エラーを記録しました。Trial003は補正候補の生成までです。

[再現手順](#reproduction) · [STEP01の結果](examples/step01/summary.json) · [全動作指令](examples/step01/all_actions.csv) · [STEP02の動画を生成](#step02) · [デモ動画6本](#videos) · [STEP03〜06の実行](#step03) · [STEP07の実測と解析](#step07) · [手動試験](#step08) · [指令生成](#step09) · [実機結果・補正](#step10) · [提出後の追加実験 STEP01A〜F（Pick and Place）](#extra-01f)

---

## 1. プロジェクト概要（Overview）

本プロジェクトは、東京大学 松尾・岩澤研究室が提供する
「Physical AI 2026 応用編2 エンジニアリング」の
最終課題として取り組んでいる研究開発プロジェクトです。

- [Physical AI 2026 応用編2 エンジニアリング](https://weblab.t.u-tokyo.ac.jp/lecture/course-list/physical-ai/advanced2/)

学習済み世界モデル（World Model）である LeWorldModel（LeWM）を利用し、
画像を目標として計画されたロボットの動作を、
異なる機構を持つ低価格ロボットアーム SO-101 へ転移することを目的としています。

世界モデルによる動作計画、逆運動学（IK）、物理シミュレーション、
実機への動作変換を組み合わせ、Sim-to-Realの実現を目指します。

### 1.1 Key Results（先行シミュレーション）

| Experiment | Result |
|---|---:|
| LeWM Cube Lift | 233.11 mm |
| SO-101 Trajectory Tracking RMSE | 0.138 mm |
| SO-101 Cube Lift | 39.98 mm |
| Dual-Finger Contact during Hold | 100% |
| Trajectory Data Reduction | 98.05% |
| Additional Model Training | None |

> All results above are obtained from simulation.
> Trial002 lifted the cube in one hardware run and missed it in another. ID6 reported overload during torque shutdown. Trial003 was generated offline only.

### 1.2 公開済みデータ

[STEP01の保存結果](examples/step01/)には、初期状態、動作指令、軌道、評価値が含まれます。数値の確認だけならデータセットのダウンロードは不要です。[STEP02](#step02)では、このデータから比較動画を生成できます。推論の再実行や学習済み重みの取得は不要です。

---

## 2. 研究背景（Background）

世界モデルは、環境との相互作用によって生じる未来の状態を予測し、
目標達成に向けた行動計画に利用できるモデルです。

世界モデルが学習した環境と実際に利用するロボットでは、
以下のような違いが存在します。

- ロボットアームの構造
- 関節数および可動範囲
- アームの長さ
- グリッパーの形状
- 作業空間
- 制御方式
- 重力、摩擦、機械的特性

これらの違いを考慮し、学習済み世界モデルの行動計画を
異なるロボットへ転移する方法を検討します。

本プロジェクトでは、世界モデルの追加学習を行わず、
幾何学的変換と物理シミュレーションによる転移を試みます。

特に、異なる身体構造を持つロボット間での動作転移
（Cross-Embodiment Transfer）に着目します。

---

## 3. 研究目的（Objectives）

本研究では、以下の課題に取り組みます。

1. 学習済み世界モデルによる物体把持・持ち上げ動作の計画
2. 異なるロボット機構間での手先軌道の変換
3. 逆運動学によるSO-101の関節角度の算出
4. MuJoCoによる物理的な把持動作の検証
5. シミュレーション結果から実機用動作指令への変換
6. 実機とシミュレーションの比較評価

最終的には、異なるロボット環境で学習された世界モデルを、
低価格なロボットアームへ応用する可能性を検証します。

### 3.1 Research Questions

- 学習済み世界モデルを追加学習なしで異機種ロボットに応用できるか。
- 世界モデルによって計画された手先軌道を幾何学的に変換できるか。
- 変換された軌道によって物理シミュレーション上で把持動作を実現できるか。
- シミュレーションで得られた関節軌道を実機の動作指令に変換できるか。
- シミュレーションと実機の間にどの程度の差異が生じるか。

---

## 4. システム構成（System Architecture）

```mermaid
flowchart TD

    subgraph WM["World Model Planning"]
        A[Pretrained LeWorldModel]
        B[Image Goal]
        C[Model Predictive Control]
        D[UR5e Cube Manipulation]
    end

    subgraph RT["Cross-Embodiment Transfer"]
        E[End-Effector Trajectory]
        F[Coordinate Transformation]
        G[Inverse Kinematics]
    end

    subgraph SIM["SO-101 Simulation"]
        H[MuJoCo Simulation]
        I[Cube Grasp and Lift]
        J[Joint Angle Extraction]
        K[Gripper Mapping]
    end

    subgraph REAL["Sim-to-Real"]
        L[Physical Gripper Calibration]
        M[STEP09 JSON and JSONL]
        N[Physical SO-101]
        O[Simulation vs Real Evaluation]
    end

    A --> C
    B --> C
    C --> D
    D --> E
    E --> F
    F --> G
    G --> H
    H --> I
    I --> J
    I --> K
    K --> L
    J --> M
    L --> M
    M --> N
    N --> O
    I --> O
    O --> P[Trial003 offline correction]
```

実機の試行結果をSTEP09に戻し、補正候補をオフラインで生成しました。

---

## 5. 使用技術（Technologies）

| 項目 | 使用技術 |
|---|---|
| 世界モデル | LeWorldModel (LeWM) |
| モデルアーキテクチャ | JEPA |
| 行動計画 | Model Predictive Control (MPC) |
| 最適化 | Cross-Entropy Method (CEM) |
| 軌道変換 | Inverse Kinematics (IK) |
| 物理シミュレーション | MuJoCo |
| ロボットモデル | MuJoCo Menagerie |
| 元ロボット | UR5e + Robotiq Gripper |
| 転移先ロボット | SO-101 |
| 実機計測・制御 | Hugging Face LeRobot |
| 深層学習フレームワーク | PyTorch |
| 数値計算 | NumPy / SciPy |
| 動画生成 | FFmpeg |
| 開発言語 | Python |
| 計算環境 | AWS EC2 / NVIDIA GPU |
| パッケージ管理 | uv |

---

## 6. 実験工程（Experimental Pipeline）

全10工程です。STEP01〜06はEC2、STEP07はThinkPadでの計測とEC2での解析、STEP08とSTEP10は実機試験、STEP09はEC2での指令生成と実測データの解析です。

| STEP | プログラム | 内容 | 新環境 |
|---|---|---|---|
| 共通 | [LeWM_Model.py](scripts/LeWM_Model.py) | モデル構築・重み読み込み | 確認済み |
| 01 | [01_LeWM_Cube_Inference.py](scripts/01_LeWM_Cube_Inference.py) | Cube初期Y=0で推論 | 再現済み |
| 02 | [02_LeWM_Cube_Replay.py](scripts/02_LeWM_Cube_Replay.py) | 全50フレームの比較動画・位置誤差の評価 | 再現済み |
| [03](#step03) | [03_SO101_Retarget.py](scripts/03_SO101_Retarget.py) | IK変換・縮尺探索・全軌道再現 | 再現済み |
| [04](#step04) | [04_SO101_Grasp.py](scripts/04_SO101_Grasp.py) | Cube把持・持ち上げ | 再現済み |
| [05](#step05) | [05_SO101_Relative.py](scripts/05_SO101_Relative.py) | 相対関節角度の抽出・圧縮 | 再現済み |
| [06](#step06) | [06_SO101_GripperMapping.py](scripts/06_SO101_GripperMapping.py) | グリッパー開口幅の算出 | 再現済み |
| [07](#step07) | [07_SO101_Calibration.py](scripts/07_SO101_Calibration.py) | ID6ポイントと先端開口幅の対応付け | 実測・解析済み |
| [08](#step08) | 1.test_motor.py | 手動で把持・持ち上げを記録 | 実施済み |
| [09](#step09) | [09_SO101_SimToReal.py](scripts/09_SO101_SimToReal.py) | JSON・JSONL生成と実測誤差の解析 | Trial003まで生成 |
| [10](#step10) | 3.test_motor.py | SO-101の実機試験 | Trial001・002を実施 |

---

## 7. 実験方法（Methodology）

### 7.1 Role of the World Model

本研究では、世界モデルによる動作計画と、
異なるロボット機構への動作変換を以下のように分担しています。

| 処理 | 手法 |
|---|---|
| 画像特徴量抽出 | LeWM Encoder |
| 未来の潜在状態予測 | LeWM Predictor |
| 行動計画 | MPC / CEM |
| 初期接近動作 | Expert Trajectory |
| 手先軌道変換 | Geometric Transformation |
| 関節角度算出 | Inverse Kinematics |
| 把持・保持動作 | Scripted Control |
| 物理挙動検証 | MuJoCo |
| 実機指令変換 | STEP09 相対角度・開口幅変換 |

SO-101専用の追加学習は実施していません。

本研究では、学習済み世界モデルを利用した行動計画と、
ロボット固有の幾何学的・物理的制約を考慮した
動作変換を組み合わせています。

### 7.2 STEP01 — World Model Planning

学習済みLeWMを使用し、Cubeの把持・持ち上げ動作を計画します。

SO-101への転移を容易にするため、
Cubeの初期位置およびグリッパーの方向を調整します。

| パラメータ | 設定値 |
|---|---:|
| Episode | 109 |
| Seed | 42 |
| Cube X | 521.983 mm |
| Cube Y | 0 mm |
| Cube Z | 20 mm |
| Planning Samples | 512 |
| CEM Iterations | 12 |
| Batch Size | 128 |
| Branch Frame | 24 |
| Goal Frame | 49 |
| Total Frames | 50 |

初期動作には姿勢補正を加えたExpert軌道を使用し、
Frame 24以降はExpert画像を中間目標としたLeWMによる
XZ方向のMPC計画を行います。

グリッパーの閉鎖指令は固定しています。

また、Cubeの初期位置をY=0に設定し、
グリッパーの向きを正面方向に補正しています。

### 7.3 STEP02 — Full Trajectory Reconstruction

**YouTube｜ExpertとLeWM MPCの比較**　<https://youtu.be/IpWpDi4lKIA>

世界モデルによる計画開始前のExpert軌道を含め、
Frame 0からFrame 49までの動作を復元します。

以下の情報を取得します。

- 手先のXYZ座標
- 手先の姿勢
- グリッパー開閉状態
- Cubeの位置および姿勢
- 各フレームのレンダリング画像
- 相対移動軌道

この結果をSO-101への軌道変換に使用します。

### 7.4 STEP03 — Cross-Embodiment Transfer

世界モデルによる計画を含む手先軌道を抽出し、
SO-101の作業空間に合わせて変換します。

- 相対座標への変換
- XZ平面への投影
- 軌道の縮尺調整
- 逆運動学による関節角度算出
- 全50フレームの動作再現

複数の軌道縮尺を評価し、位置誤差、姿勢偏差および
関節角度の変化を考慮して適切な縮尺を選択します。

| Scale | Max IK Error | Orientation Deviation | Selected |
|---:|---:|---:|:---:|
| 1.00 | 1.984 mm | 93.03° | |
| 0.80 | 2.448 mm | 80.04° | |
| 0.60 | 3.175 mm | 63.16° | |
| 0.50 | 2.919 mm | 51.03° | |
| 0.40 | 2.090 mm | 35.78° | |
| 0.30 | 1.019 mm | 19.31° | |
| 0.20 | 0.196 mm | 4.62° | ✅ |

公開用環境のFrame 0〜49で評価しました。全フレームのIKが収束し、最大位置誤差3 mm以下、最大姿勢偏差10°以下、隣接フレームの最大関節変化12°以下を満たした候補は0.20のみでした。

### 7.5 STEP04 — Physics-Based Grasping

**YouTube｜SO-101によるCubeの把持と持ち上げ**　<https://youtu.be/v0cVruJvnd0>

MuJoCo上にCubeを配置し、
SO-101による物理的な把持と持ち上げを検証します。

| パラメータ | 設定値 |
|---|---:|
| Cube Size | 50 × 50 × 50 mm |
| Cube Mass | 50 g（仮定） |
| Cube X | 210 mm |
| Cube Y | 0 mm |
| Cube Z | 25 mm |
| Platform Height | 0 mm |

以下の動作フェーズを使用します。

| Phase | 動作 |
|---|---|
| INITIAL | 初期姿勢 |
| OPEN | グリッパーを開く |
| APPROACH | Cubeへの接近 |
| DESCEND | Cubeへの下降 |
| CLOSE | グリッパーを閉じる |
| GRIP | 把持 |
| LIFT | Cubeの持ち上げ |
| HOLD | 持ち上げた状態で保持 |

接近・持ち上げ軌道にはSTEP03の全軌道を利用し、
グリッパーの開閉および保持動作は個別に設計しています。

### 7.6 STEP05 — Joint Angle Extraction and Compression

**YouTube｜6軸の相対角度とキーフレーム**　<https://youtu.be/BwfXN69oOCA>

物理シミュレーションから各関節の角度を抽出し、
実機への転移に向けて相対角度への変換と軌道圧縮を行います。

| Motor ID | Joint | 機能 |
|---|---|---|
| ID1 | Shoulder Pan | ベース旋回 |
| ID2 | Shoulder Lift | 肩関節 |
| ID3 | Elbow Flex | 肘関節 |
| ID4 | Wrist Flex | 手首屈曲 |
| ID5 | Wrist Roll | 手首回転 |
| ID6 | Gripper | グリッパー開閉 |

以下の情報を抽出します。

- 初期関節角度
- 各時刻の目標関節角度
- シミュレーション上の実関節角度
- 初期姿勢からの相対角度
- 各ステップ間の角度変化
- 各関節の累積移動角度
- 軌道圧縮後のキーフレーム

### 7.7 STEP06 — Gripper Mapping

**YouTube｜グリッパーの開口幅**　<https://youtu.be/q73qahuCVXM>

MuJoCo上のグリッパー関節角度と、
グリッパーの開口幅との対応関係を算出します。

実機側のグリッパーポイントとシミュレーション角度を
開口幅（mm）という共通の物理量を介して変換するための準備です。

以下の2種類の距離を算出します。

- Tip Gap — グリッパー先端の衝突形状間の距離
- Pad Minimum — 指定した把持面の衝突形状間の最短距離

### 7.8 STEP07 — Physical Gripper Calibration

実機のグリッパーを無負荷で開閉し、ID6の読取ポイントと指先の内側の距離を測定しました。開く方向と閉じる方向の対応曲線を別々に作り、STEP06の先端開口幅を実機の位置に換算しました。[測定手順と解析結果](#step07) を参照してください。

### 7.9 STEP08 — 手動把持試験

[手動試験](#step08)で実機の初期姿勢と把持時の関節値を記録し、軌道変換後の比較に使いました。

### 7.10 STEP09 — 軌道変換

[STEP09](#step09)で同じキーフレームから単関節と同時関節の指令を生成しました。

### 7.11 STEP10 — 実機評価

[STEP10](#step10)で同時関節指令を実行し、実測値と元の相対目標の差から次の補正候補を計算しました。

---

## 8. 先行実験の結果（Original Experiments）

本章は先行環境での結果です。公開用環境の結果は[第12章](#reproduction)にまとめています。

### 8.1 LeWMによるCube持ち上げ

| 評価項目 | 結果 |
|---|---:|
| Expert最終持ち上げ高さ | 245.03 mm |
| LeWM MPC最終持ち上げ高さ | 233.11 mm |
| LeWM MPC最大持ち上げ高さ | 234.45 mm |
| Cube最終位置誤差 | 15.63 mm |
| 手先最終位置誤差 | 16.72 mm |
| 最大グリッパー方向偏差 | 2.168° |

Cube最終位置誤差および手先最終位置誤差は、
Expertの最終状態を基準として算出しています。

### 8.2 SO-101への軌道変換

| 評価項目 | 結果 |
|---|---:|
| 軌道縮尺 | 0.20 |
| 元フレーム数 | 50 |
| 最大IK位置誤差 | 0.196 mm |
| 最大姿勢偏差 | 4.424° |
| 軌道追従RMSE | 0.138 mm |
| 最大軌道追従誤差 | 0.275 mm |
| 最大関節角度変化／元フレーム | 3.007° |

上記はSTEP03の全フレームを対象とした評価結果です。

軌道追従誤差は、縮尺変換後のSO-101目標軌道に対する
シミュレーション上の追従誤差です。

### 8.3 SO-101による物理把持シミュレーション

| 評価項目 | 結果 |
|---|---:|
| Cube把持 | Success |
| 最大持ち上げ高さ | 40.95 mm |
| 最終持ち上げ高さ | 39.98 mm |
| 保持中の両指接触率 | 100% |
| 保持中の支持面接触率 | 0% |
| 動作時間 | 12.8 sec |

### 8.4 SO-101の初期関節角度と累積移動角度

STEP04の物理シミュレーション結果を示します。

| Motor ID | Initial Angle | Net Change | Total Travel |
|---|---:|---:|---:|
| ID1 | 6.603° | 0.000° | 1.220° |
| ID2 | -14.722° | +0.027° | 32.271° |
| ID3 | 18.165° | +2.008° | 18.729° |
| ID4 | 90.928° | -1.991° | 40.915° |
| ID5 | 97.362° | 0.000° | 0.072° |
| ID6 | 41.692° | -14.635° | 63.699° |

- Initial Angle — 初期関節角度
- Net Change — 初期位置から終了位置までの角度差
- Total Travel — 全動作区間における絶対角度変化の累積値

ID6はMuJoCo上の関節角度です。
LeRobotのグリッパーポイントへの換算は[STEP07](#step07)で先端開口幅を介して行いました。

### 8.5 軌道圧縮

| 評価項目 | 結果 |
|---|---:|
| 元サンプル数 | 2,561 |
| 圧縮後キーフレーム数 | 50 |
| データ点削減率 | 98.05% |
| 許容誤差 | 0.25° |
| 最大復元誤差 | 0.223° |

圧縮後のキーフレームは複数関節の同時動作を表しています。
STEP09で単関節JSONと同時関節JSONLに変換しました。

### 8.6 グリッパー開口幅

| Phase | Control Angle | SIM Angle | Tip Gap | Pad Minimum |
|---|---:|---:|---:|---:|
| INITIAL | 41.692° | 41.692° | 70.622 mm | 64.042 mm |
| OPEN | 65.890° | 65.905° | 99.304 mm | 84.350 mm |
| APPROACH | 65.890° | 65.890° | 99.287 mm | 84.340 mm |
| DESCEND | 65.890° | 65.890° | 99.287 mm | 84.340 mm |
| CLOSE | 20.054° | 29.839° | 55.341 mm | 51.507 mm |
| GRIP | 20.054° | 29.372° | 54.726 mm | 50.998 mm |
| LIFT | 20.054° | 27.137° | 51.770 mm | 48.559 mm |
| HOLD | 20.054° | 27.057° | 51.662 mm | 48.471 mm |

Cube保持時には、閉鎖指令角度と実際の関節角度に差が生じています。

この差は、物体との接触を伴う把持動作において、
指令角度と実際の開口状態を区別する必要性を示しています。

> 上記は特定の実験条件におけるシミュレーション結果です。
> 複数条件での成功率および実機での再現性は今後評価します。

---

<a id="videos"></a>

## 9. デモ動画（YouTube）

| STEP | 動画 | 見どころ |
|---|---|---|
| 02 | <https://youtu.be/IpWpDi4lKIA> | 初期姿勢からExpertとMPCを比較。Frame 24から計画が分岐 |
| 04 | <https://youtu.be/v0cVruJvnd0> | 指が閉じてからCubeが床を離れ、空中で保持されるまで |
| 05 | <https://youtu.be/BwfXN69oOCA> | 6軸の目標角度、シミュレーション角度、圧縮後のキーフレーム |
| 06 | <https://youtu.be/q73qahuCVXM> | グリッパー先端間とパッド間の距離の違い |
| 10 · Trial001 | <https://youtu.be/XNpXB_gZ7dE> | 実機での接近、挟み込み、持ち上げ中の滑落 |
| 10 · Trial002 | <https://youtu.be/n1RQuhD1fZk> | 関節の移動幅を最大2°に分割した実機試験 |

---

## 10. 実行環境（Environment）

### 10.1 Hardware and Software

初回実験で使用した環境を示します。

| 項目 | 環境 |
|---|---|
| Cloud | AWS EC2 |
| Instance | g4dn.xlarge |
| GPU | NVIDIA Tesla T4 16GB |
| OS | Ubuntu 24.04 |
| Python | 3.10.19 |
| Package Manager | uv |
| Physics Engine | MuJoCo 3.17.0 |
| Rendering | EGL |

### 10.2 Repository Structure

GitHubに収録したファイルと、実行時に作成するディレクトリを示します。

```text
LeWM-SO101/
├── README.md
├── LICENSE.md
├── .gitignore
├── requirements.txt
├── scripts/
│   ├── LeWM_Model.py
│   ├── 01_LeWM_Cube_Inference.py
│   ├── 02_LeWM_Cube_Replay.py
│   ├── 03_SO101_Retarget.py
│   ├── 04_SO101_Grasp.py
│   ├── 05_SO101_Relative.py
│   ├── 06_SO101_GripperMapping.py
│   ├── 07_SO101_Calibration.py
│   └── 09_SO101_SimToReal.py
├── hardware/
│   ├── 1.test_motor.py
│   ├── 2.test_motor.py
│   ├── 3.test_motor.py
│   └── hw_requirements.txt
├── external/
│   ├── le-wm/
│   └── mujoco_menagerie/robotstudio_so101/
├── examples/                 # step01/ 〜 step09/（STEP10の実測を含む） の入力・結果例
├── checkpoints/hf_cube/      # ローカルに取得
│   ├── config.json
│   └── weights.pt
├── datasets/
│   └── cube_single_expert.h5 # ローカルで展開
├── results/                  # step01/ 〜 step06/、step09/ の実行別出力
└── logs/                     # 実行ログ
```

`scripts/`、`hardware/`、`external/`、`examples/` をGitで管理しています。
`checkpoints/`、`datasets/`、`results/`、`logs/` はローカル専用です。

### 10.3 External Dependencies

| Repository | Purpose |
|---|---|
| [LeWorldModel](https://github.com/lucas-maes/le-wm) | 世界モデル・推論 |
| [MuJoCo](https://github.com/google-deepmind/mujoco) | 物理シミュレーション |
| [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie) | SO-101ロボットモデル |
| [LeRobot](https://github.com/huggingface/lerobot) | 実機グリッパーの操作・位置読取 |

学習済みモデルおよび大容量データセットは、
外部の配布元から取得する構成とします。

---

## 11. 環境構築（Installation）

本プロジェクトでは、Pythonのパッケージ管理および仮想環境管理に
[uv](https://github.com/astral-sh/uv) を使用します。

以下はAWS EC2（Ubuntu 24.04）における環境構築手順です。

`/opt` および `/usr/local/bin` への書き込み権限がある環境を想定しています。

### 11.1 uvのインストール

Ubuntuの基本ツールが未導入の場合は、先に以下を実行します。GPU推論にはNVIDIAドライバとEGLが利用できる環境が必要です。

```bash
sudo apt-get update
sudo apt-get install -y git curl zstd libegl1
nvidia-smi
```

uvをインストールします。

```bash
curl -LsSf https://astral.sh/uv/install.sh | \
    env UV_INSTALL_DIR=/usr/local/bin sh
```

インストール確認

```bash
uv --version
```

### 11.2 Python仮想環境の作成

Python 3.10.19を使用します。

```bash
mkdir -p /opt/uvenv

cd /opt/uvenv

uv venv --python 3.10.19 lewm-so101
```

### 11.3 仮想環境の有効化

```bash
source /opt/uvenv/lewm-so101/bin/activate
```

Pythonバージョンと実行パスを確認します。

```bash
python --version
which python
```

Expected output

```text
Python 3.10.19
/opt/uvenv/lewm-so101/bin/python
```

### 11.4 リポジトリの取得

`/opt` ディレクトリ直下に本リポジトリをクローンします。

```bash
cd /opt

git clone https://github.com/takeofuture/LeWM-SO101.git

cd /opt/LeWM-SO101
```

以降のコマンドは、特に指定がない限り、
`/opt/LeWM-SO101` を作業ディレクトリとして実行します。

### 11.5 ディレクトリ構成

EC2上のディレクトリ構成は以下のとおりです。

```text
/opt/
├── uvenv/
│   └── lewm-so101/       # Python virtual environment
│
└── LeWM-SO101/           # Project repository
```

### 11.6 Pythonパッケージのインストール

本プロジェクトでは、CUDA 12.6対応のPyTorchを使用します。

実験環境の再現性を確保するため、シミュレーション実験に成功した
Python仮想環境から `uv pip freeze` を使用してパッケージ一覧を取得し、
`requirements.txt` に記録しています。

#### 11.6.1 PyTorchのインストール

CUDA対応版のPyTorchは専用のパッケージインデックスから取得するため、
他の依存パッケージより先にインストールします。

```bash
uv pip install \
    --index-url https://download.pytorch.org/whl/cu126 \
    torch==2.8.0+cu126 \
    torchvision==0.23.0+cu126
```

#### 11.6.2 依存パッケージのインストール

```bash
uv pip install -r requirements.txt
```

初回の再現環境構築では、186パッケージの依存関係が解決されました。

> **Note**
>
> CUDA対応版のPyTorchを事前にインストールせずに
> `requirements.txt` のみを使用した場合、
> `torch==2.8.0+cu126` が見つからず、
> 依存関係の解決に失敗する場合があります。
>
> 必ず11.6.1から順番に実行してください。

#### 11.6.3 依存関係の確認

```bash
uv pip check
```

インストールされたパッケージ一覧を確認します。

```bash
uv pip list
```

#### 11.6.4 GPUおよび主要ライブラリの動作確認

```bash
python - <<'PY'
import sys
import torch
import torchvision
import mujoco
import numpy
import scipy
import h5py
import hdf5plugin
import transformers
import stable_pretraining
import stable_worldmodel

from stable_worldmodel.envs.ogbench.cube_env import CubeEnv

print("=" * 60)
print("Python       :", sys.version)
print("Executable   :", sys.executable)
print("PyTorch      :", torch.__version__)
print("Torchvision  :", torchvision.__version__)
print("CUDA         :", torch.version.cuda)
print("GPU          :", torch.cuda.is_available())
print("MuJoCo       :", mujoco.__version__)
print("NumPy        :", numpy.__version__)
print("SciPy        :", scipy.__version__)
print("Transformers :", transformers.__version__)
print("CubeEnv      : Import OK")

if torch.cuda.is_available():
    print("GPU Device   :", torch.cuda.get_device_name(0))
    print("GPU Test     :", torch.ones(3, device="cuda"))

print("=" * 60)
PY
```

Expected output（主要項目）

```text
Executable   : /opt/uvenv/lewm-so101/bin/python
PyTorch      : 2.8.0+cu126
Torchvision  : 0.23.0+cu126
CUDA         : 12.6
GPU          : True
MuJoCo       : 3.17.0
NumPy        : 2.2.6
SciPy        : 1.15.3
Transformers : 4.57.6
CubeEnv      : Import OK
GPU Device   : Tesla T4
GPU Test     : tensor([1., 1., 1.], device='cuda:0')
```

#### 11.6.5 主要パッケージのバージョン

| Category | Package | Version |
|---|---|---|
| Python | Python | 3.10.19 |
| Deep Learning | torch | 2.8.0+cu126 |
| Deep Learning | torchvision | 0.23.0+cu126 |
| World Model | stable-worldmodel | 0.1.1 |
| World Model | stable-pretraining | 0.1.7 |
| World Model | transformers | 4.57.6 |
| World Model | timm | 1.0.32 |
| World Model | einops | 0.8.2 |
| Simulation | mujoco | 3.17.0 |
| Simulation | ogbench | 1.2.2 |
| Simulation | gymnasium | 1.4.0 |
| Simulation | dm-control | 1.0.50 |
| Numerical Computing | numpy | 2.2.6 |
| Numerical Computing | scipy | 1.15.3 |
| Dataset | h5py | 3.16.0 |
| Dataset | hdf5plugin | 7.1.0 |
| Dataset | pyarrow | 20.0.0 |
| Visualization | matplotlib | 3.10.9 |
| Visualization | pillow | 11.3.0 |
| Rendering | glfw | 2.11.1 |
| Rendering | PyOpenGL | 4.0.0 |

全パッケージのバージョンについては
[requirements.txt](requirements.txt) を参照してください。

### 11.7 外部ライブラリ・ロボットモデルの準備

本プロジェクトでは、実験環境の再現性を確保するため、
LeWorldModelのソースコードおよびMuJoCo Menagerieの
SO-101ロボットモデルを `external/` ディレクトリに同梱しています。

本リポジトリをクローンした場合、これらの外部リポジトリを
個別にダウンロードする必要はありません。

#### 11.7.1 外部リポジトリ

| Repository | Purpose | Size |
|---|---|---:|
| [LeWorldModel](https://github.com/lucas-maes/le-wm) | 世界モデル・推論 | 5.9 MB |
| [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/main/robotstudio_so101) | SO-101ロボットモデル | 19 MB |

MuJoCo Menagerieについては、本実験で使用する
`robotstudio_so101` ディレクトリのみを収録しています。

各外部コードおよびモデルには、オリジナルのライセンスが適用されます。

#### 11.7.2 ディレクトリ構成

```text
external/
├── le-wm/
│   ├── LICENSE
│   ├── README.md
│   ├── assets/
│   ├── config/
│   ├── eval.py
│   ├── jepa.py
│   ├── module.py
│   ├── train.py
│   └── utils.py
│
└── mujoco_menagerie/
    └── robotstudio_so101/
        ├── LICENSE
        ├── README.md
        ├── CHANGELOG.md
        ├── assets/
        ├── scene.xml
        ├── scene_box.xml
        ├── so101.png
        └── so101.xml
```

#### 11.7.3 LeWMおよびMuJoCoモデルの読み込み確認

以下のコマンドで、世界モデルの主要クラスと
SO-101の物理モデルが正常に読み込めることを確認します。

```bash
cd /opt/LeWM-SO101

python - <<'PY'
import sys
from pathlib import Path

ROOT = Path.cwd()

sys.path.insert(0, str(ROOT / "external/le-wm"))

print("=== LeWM ===")

from jepa import JEPA
from module import ARPredictor, Embedder, MLP

print("JEPA        : OK")
print("ARPredictor : OK")
print("Embedder    : OK")
print("MLP         : OK")

print("\n=== MuJoCo SO-101 ===")

import mujoco

model_dir = ROOT / "external/mujoco_menagerie/robotstudio_so101"

for name in ["so101.xml", "scene.xml", "scene_box.xml"]:
    model = mujoco.MjModel.from_xml_path(str(model_dir / name))
    print(name, "OK",
          "nq =", model.nq,
          "nu =", model.nu)

print("\n=== ALL IMPORTS PASSED ===")
PY
```

#### 11.7.4 実行結果

```text
=== LeWM ===
JEPA        : OK
ARPredictor : OK
Embedder    : OK
MLP         : OK

=== MuJoCo SO-101 ===
so101.xml OK nq = 6 nu = 6
scene.xml OK nq = 6 nu = 6
scene_box.xml OK nq = 13 nu = 6

=== ALL IMPORTS PASSED ===
```

| Model | nq | nu |
|---|---:|---:|
| so101.xml | 6 | 6 |
| scene.xml | 6 | 6 |
| scene_box.xml | 13 | 6 |

- nq — 一般化位置座標の次元数
- nu — アクチュエータ制御入力の次元数

この段階では、学習済みモデルおよびExpertデータセットは
まだ必要ありません。

### 11.8 学習済み世界モデルの取得

本研究では、Hugging Faceで公開されている
Cube操作タスク用の学習済みLeWorldModel（LeWM）を使用します。

SO-101への動作転移にあたり、追加学習（Fine-tuning）は実施していません。

#### 11.8.1 Pretrained Model

| Item | Value |
|---|---|
| Model | LeWorldModel (LeWM) |
| Task | Cube Manipulation |
| Model Size | 72.3 MB |
| Fine-tuning | None |
| Provider | Hugging Face |

- [LeWM Cube Pretrained Model](https://huggingface.co/quentinll/lewm-cube)

#### 11.8.2 モデルのダウンロード

```bash
cd /opt/LeWM-SO101

mkdir -p checkpoints/hf_cube

time curl -fL --retry 5 -C - \
    https://huggingface.co/quentinll/lewm-cube/resolve/main/config.json \
    -o checkpoints/hf_cube/config.json

time curl -fL --retry 5 -C - \
    https://huggingface.co/quentinll/lewm-cube/resolve/main/weights.pt \
    -o checkpoints/hf_cube/weights.pt
```

#### 11.8.3 ダウンロード結果の確認

```bash
ls -lh checkpoints/hf_cube/

cat checkpoints/hf_cube/config.json
```

Expected output

```text
checkpoints/
└── hf_cube/
    ├── config.json
    └── weights.pt
```

| File | Size |
|---|---:|
| config.json | 1,313 bytes |
| weights.pt | 72,291,425 bytes |

#### 11.8.4 Model Architecture

取得したconfig.jsonに基づくモデル構成は以下のとおりです。

| Parameter | Value |
|---|---|
| Model | LeWorldModel |
| Architecture | JEPA |
| Encoder | Vision Transformer Tiny |
| Image Size | 224 × 224 |
| Patch Size | 14 × 14 |
| History Frames | 3 |
| Latent Dimension | 192 |
| Predictor Depth | 6 |
| Attention Heads | 16 |
| Attention Head Dimension | 64 |
| Action Input Dimension | 25 |
| Action Embedding Dimension | 192 |
| MLP Hidden Dimension | 2048 |
| Dropout | 0.1 |

学習済みモデルはGitHubリポジトリに含めていません。
上記コマンドを使用して取得してください。

### 11.9 Expertデータセットの取得・展開

本研究では、Hugging Faceで公開されている
LeWM Cubeタスク用のExpertデータセットを使用します。

追加学習は実施しませんが、以下の処理にExpertデータを使用します。

- 初期状態の取得
- 初期接近動作（Expert Prefix）の再現
- MPCの中間目標画像の生成
- 行動データの平均値・標準偏差の算出
- Expert軌道と世界モデルによる計画結果の比較評価

#### 11.9.1 Dataset

| Item | Value |
|---|---|
| Dataset | LeWM Cube |
| File | cube_single_expert.tar.zst |
| Compressed Size | 46.2 GB (43.0 GiB) |
| Compression | Zstandard |
| Episode Used | 109 |
| Download Time | 5 min 35 sec (AWS EC2実測値) |

- [LeWM Cube Expert Dataset](https://huggingface.co/datasets/quentinll/lewm-cube)

#### 11.9.2 ディスク容量の確認

ダウンロード前にディスクの空き容量を確認してください。

```bash
df -h /opt
```

圧縮ファイルの保存領域（約46.2 GB）に加えて、
推論用データの展開領域が必要です。

#### 11.9.3 データセットのダウンロード

```bash
cd /opt/LeWM-SO101

mkdir -p datasets

time curl -fL --retry 5 -C - \
    https://huggingface.co/datasets/quentinll/lewm-cube/resolve/main/cube_single_expert.tar.zst \
    -o datasets/cube_single_expert.tar.zst
```

ダウンロードが途中で中断された場合は、
同じコマンドを再実行することで途中から再開できます。

#### 11.9.4 ダウンロード結果の確認

```bash
ls -lh datasets/
```

Expected output

```text
datasets/
└── cube_single_expert.tar.zst    43G
```

今回の実験ではCubeタスクのみを対象としているため、
PushTなどの他タスク用データセットは不要です。

#### 11.9.5 推論用データの抽出

ダウンロードしたZstandard圧縮ファイルから、
推論に必要なHDF5ファイルを抽出します。

##### Zstandardのインストール

```bash
sudo apt-get update
sudo apt-get install -y zstd
```

##### データセットの展開

```bash
cd /opt/LeWM-SO101

set -o pipefail

time zstd -dc datasets/cube_single_expert.tar.zst | \
    tar -xOf - --no-anchored cube_single_expert.h5 \
    > datasets/cube_single_expert.h5.part \
    && mv datasets/cube_single_expert.h5.part \
          datasets/cube_single_expert.h5
```

ストリーム処理によって、中間のtarファイルを生成せず、
必要なHDF5ファイルを直接抽出します。

##### 展開結果の確認

```bash
ls -lh datasets/
```

Expected output

```text
datasets/
├── cube_single_expert.tar.zst    43G
└── cube_single_expert.h5         95G
```

##### 必要なディスク容量

| File | Size |
|---|---:|
| 圧縮データセット | 約43 GiB |
| 展開後のHDF5 | 約95 GiB |
| 合計 | 約138 GiB |

上記に加えて、実験結果および動画の保存領域が必要です。

##### HDF5データセットの読み込み確認

```bash
python - <<'PY'
import h5py
import hdf5plugin

path = "datasets/cube_single_expert.h5"

with h5py.File(path, "r") as f:
    for key in f.keys():
        obj = f[key]
        if isinstance(obj, h5py.Dataset):
            print(f"{key:40s} {str(obj.shape):25s} {obj.dtype}")

    ep = 109
    offset = int(f["ep_offset"][ep].item())
    length = int(f["ep_len"][ep].item())

    print()
    print("Episode :", ep)
    print("Offset  :", offset)
    print("Length  :", length)
    print("Cube XYZ:", f["privileged_block_0_pos"][offset])
    print("Action  :", f["action"][offset])

print("HDF5 READ OK")
PY
```

本実験ではEpisode 109を使用します。

データセットは追加学習には使用せず、初期状態の取得、
Expert参照軌道の生成および行動データの正規化に使用します。

#### 11.9.6 ダウンロード対象ファイル一覧

| Directory | File | Size |
|---|---|---:|
| checkpoints/hf_cube/ | config.json | 1.3 KB |
| checkpoints/hf_cube/ | weights.pt | 72.3 MB |
| datasets/ | cube_single_expert.tar.zst | 46.2 GB |

> **Note**
>
> 学習済みモデルおよびデータセットはGitHubの管理対象外です。
> `.gitignore` により、それぞれのディレクトリを除外しています。
>
> STEP01から推論する場合に取得してください。保存済みの指令でSTEP02から始める場合は不要です。

#### 11.9.7 所要時間と展開後の整理

今回のEC2環境では圧縮ファイルの取得に5分35秒、HDF5の展開に18分05秒かかりました。読み込みを確認した後は、必要に応じて圧縮ファイルを削除すると約43 GiBを回収できます。推論に使う `.h5` は残してください。

```bash
rm -i datasets/cube_single_expert.tar.zst
```

### 11.10 環境の再起動時

EC2の再起動後やSSHで再接続した場合は、
以下のコマンドで作業環境に復帰できます。

```bash
source /opt/uvenv/lewm-so101/bin/activate

cd /opt/LeWM-SO101
```

---

<a id="reproduction"></a>

## 12. 実験の再現（Reproduction）

| 目的 | 開始位置 | 必要な入力 |
|---|---|---|
| 公開済みの結果を確認 | [評価値](examples/step01/summary.json)・[軌道](examples/step01/mpc_trajectory.csv) | リポジトリのみ |
| 世界モデルの推論を再実行 | 第11章 → STEP01 | 学習済みモデル・Expertデータ・GPU |
| 実機計測データを再解析 | [STEP07](#step07) | 保存済みCSVとPython環境。実機接続不要 |
| 実機指令と補正候補を再生成 | [STEP09](#step09)・[STEP10](#step10) | 保存済みの入力と実測ログ。実機接続不要 |
| 保存した指令から比較動画を生成 | [STEP02](#step02) | 11.1〜11.7の環境と examples/step01/ を使用。11.8・11.9は省略可能 |

**手元で再現する場合**は、次の2通りから選べます。

- 各工程を単独で確認する場合は、各節のコマンドをそのまま実行します。入力はリポジトリ内の `examples/stepNN/` です。
- 自分で生成した結果を順に使う場合は、[12.7の一括実行](#pipeline)を使います。各工程の出力は `results/` に残り、サンプルを上書きしません。

### 12.1 STEP01 — LeWM Cube Inference

#### 12.1.1 目的

Episode 109でCubeの初期Y座標を0に設定し、正面に向けたグリッパーで持ち上げる実験を再現します。STEP01では画像を推論に使用し、再生用データを保存します。動画はSTEP02で作成します。

#### 12.1.2 ソースコード

- [LeWM_Model.py](scripts/LeWM_Model.py) がモデルを構築し、学習済み重みを読み込みます。単独実行は不要です。
- [01_LeWM_Cube_Inference.py](scripts/01_LeWM_Cube_Inference.py) が姿勢補正、推論、評価、結果保存を行います。

#### 12.1.3 再現条件

| 項目 | 設定 |
|---|---|
| Episode / Seed | 109 / 42 |
| Device / Rendering | CUDA / EGL |
| Cube初期中心 XYZ | (521.983, 0.000, 20.000) mm |
| 観測履歴 | 3フレーム |
| CEM | 512候補、12反復、バッチ128 |
| 計画開始 / 最終フレーム | 24 / 49 |
| 状態数 / 動作指令数 | 50 / 49 |
| MPC計画ホライズン | 5ブロックから1ブロックまで短縮 |

#### 12.1.4 動作指令

Frame 0〜23の指令は、手首方向を補正したExpert動作です。Frame 24から5ステップごとにExpert画像を中間目標として再計画します。

| 成分 | MPC区間の扱い |
|---|---|
| dx、dz | CEMで探索 |
| dy、dyaw | 0に固定 |
| gripper | 1.0（閉じる）に固定 |

Y=0はCubeの初期位置です。横方向の指令を0にしても、接触などによって実際のY座標は変化し得ます。

#### 12.1.5 推論の流れ

```mermaid
flowchart TD
    A["Episode 109"] --> B["Cube初期Yと手首方向を補正"]
    B --> C["Expert動作でFrame 24に到達"]
    B --> D["補正後のExpertから中間目標画像を生成"]
    C --> E["現在の観測履歴"]
    E --> F["LeWMで候補の潜在状態を予測"]
    D --> G["目標との差を評価しCEMで探索"]
    F --> G
    G --> H["先頭5ステップをMuJoCoで実行"]
    H -->|再観測| E
    H -->|Frame 49| I["軌道・指令・評価値を保存"]
```

#### 12.1.6 実行コマンド

```bash
source /opt/uvenv/lewm-so101/bin/activate
cd /opt/LeWM-SO101
mkdir -p logs results
set -o pipefail

time python -u scripts/01_LeWM_Cube_Inference.py \
    --episode 109 \
    --origin 24 \
    --device cuda \
    --gl egl \
    --samples 512 \
    --iterations 12 \
    --batch 128 \
    --seed 42 \
    2>&1 | tee logs/01.log
```

正常終了すると、最終行に `STEP01 Y0 COMPLETE` と出力先が表示されます。

#### 12.1.7 入力ファイル

第11章で準備した以下のファイルを使用します。

```text
external/le-wm/jepa.py
external/le-wm/module.py
checkpoints/hf_cube/config.json
checkpoints/hf_cube/weights.pt
datasets/cube_single_expert.h5
```

#### 12.1.8 出力ファイル

保存先は `results/step01/ep00109_24_49_seed42_<timestamp>/` です。以下のリンクから今回の実行結果を確認できます。

| ファイル | 内容 |
|---|---|
| [summary.json](examples/step01/summary.json) | 設定・各計画時点の評価値・最終結果 |
| [all_actions.csv](examples/step01/all_actions.csv) | 初期接近を含む49件の動作指令 |
| [expert_actions.csv](examples/step01/expert_actions.csv) | 補正後のExpert指令 |
| [mpc_actions.csv](examples/step01/mpc_actions.csv) | Frame 24〜48のMPC指令 |
| [expert_trajectory.csv](examples/step01/expert_trajectory.csv) | 補正後のExpert軌道 |
| [mpc_trajectory.csv](examples/step01/mpc_trajectory.csv) | 初期動作を含む全50状態 |
| [relative_ee_mm.csv](examples/step01/relative_ee_mm.csv) | Frame 24以降の相対手先軌道 |
| [relative_full.csv](examples/step01/relative_full.csv) | Frame 24を基準にした全区間の相対手先軌道 |
| [alignment.csv](examples/step01/alignment.csv) | グリッパーとCubeの向き |
| [diagnostics.csv](examples/step01/diagnostics.csv) | 手先とCubeの相対位置、開口状態、上昇量 |
| [replay_inputs.npz](examples/step01/replay_inputs.npz) | 初期状態・目標マーカー・環境シード・正規化統計量 |

#### 12.1.9 再現実験の結果

実験ID `ep00109_24_49_seed42_1798413415211490165`

Frame 24のCube高さを基準にした最終上昇量は **233.076 mm** でした。補正後のExpertの最終上昇量245.026 mmに対して約95.12%です。この比率は高さの比較であり、複数試行の成功率は未評価です。

| 評価項目 | 結果 |
|---|---:|
| Expert最大上昇量 | 253.835 mm |
| Expert最終上昇量 | 245.026 mm |
| LeWM MPC最大上昇量 | 234.481 mm |
| LeWM MPC最終上昇量 | 233.076 mm |
| Expertに対するCube最終位置誤差 | 15.822 mm |
| Expertに対する手先最終位置誤差 | 16.761 mm |
| 計画開始時のグリッパー方向偏差 | −1.703° |
| MPC区間の最大方向偏差 | 2.171° |
| 最終画像の潜在表現の平均二乗誤差 | 0.049821 |

#### 12.1.10 MPCの計画結果

| 計画開始Frame | 評価Frame | 残りブロック | 予測した中間目標の平均MSE | 手先誤差 (mm) | 計画時間 (s) |
|---:|---:|---:|---:|---:|---:|
| 24 | 29 | 5 | 0.023900 | 1.857 | 1.877 |
| 29 | 34 | 4 | 0.014547 | 1.984 | 1.334 |
| 34 | 39 | 3 | 0.012204 | 5.345 | 1.005 |
| 39 | 44 | 2 | 0.014911 | 14.486 | 0.667 |
| 44 | 49 | 1 | 0.018230 | 16.761 | 0.334 |

手先誤差は各ブロック実行後のExpertとの距離です。5回の計画時間の合計は約5.22秒でした。モデル読み込みやファイル出力などは含みません。

#### 12.1.11 先行実験との比較

同じEpisode、Seed、MPC設定で、別のPython仮想環境を構築して再実行しました。差は丸める前の数値から計算しています。

| 評価項目 | 先行実験 | 再現実験 | 絶対差 |
|---|---:|---:|---:|
| Expert最終上昇量 (mm) | 245.026 | 245.026 | 0.000 |
| LeWM最終上昇量 (mm) | 233.112 | 233.076 | 0.036 |
| LeWM最大上昇量 (mm) | 234.448 | 234.481 | 0.034 |
| Cube最終位置誤差 (mm) | 15.628 | 15.822 | 0.194 |
| 手先最終位置誤差 (mm) | 16.720 | 16.761 | 0.041 |
| 最大方向偏差 (°) | 2.168 | 2.171 | 0.002 |
| 最終潜在表現MSE | 0.050010 | 0.049821 | 0.000188 |

最終上昇量の相対差は約0.0155%でした。今回の比較は同一条件の2回の実行に限られます。異なるGPUや初期条件での再現性は未確認です。

#### 12.1.12 公開済みサンプルの確認

[examples/step01/](examples/step01/) に11ファイル（EC2上のディスク使用量約92 KiB）を収録しています。次のコマンドはPython標準ライブラリだけで実行できます。

```bash
cd /opt/LeWM-SO101
python - <<'PY'
import json
from pathlib import Path
data = json.loads(Path("examples/step01/summary.json").read_text())
print("Frames", data["frame_count"], "Actions", data["action_count"])
print("Final lift", round(data["final_rise_mm"], 3), "mm")
PY
```

```text
Frames 50 Actions 49
Final lift 233.076 mm
```

<a id="step02"></a>

### 12.2 STEP02 — ExpertとLeWM MPCの比較再生

**YouTube**　<https://youtu.be/IpWpDi4lKIA>

#### 12.2.1 再生の仕組み

[02_LeWM_Cube_Replay.py](scripts/02_LeWM_Cube_Replay.py) は、同じ初期状態から2本の指令列をMuJoCoのCubeEnvで順に実行します。保存済みの位置は誤差の計算に使います。

| 入力（[examples/step01/](examples/step01/)） | 用途 |
|---|---|
| replay_inputs.npz | 初期状態、目標マーカー、環境の乱数シード |
| summary.json | 分岐フレームと終了フレーム |
| expert_actions.csv | 左画面のExpert指令 |
| all_actions.csv | 右画面のExpert前半とMPC後半を含む全指令 |
| expert_trajectory.csv、mpc_trajectory.csv | 各再生結果と比較する保存軌道 |
| relative_full.csv | SO-101への変換用に出力先へコピーする相対軌道 |

各系列は49回の指令と初期状態を含む50フレームで構成されます。右側では指令0〜23に補正済みExpertを使い、Frame 24の状態から指令24〜48にMPCを使います。最初のMPC指令の結果はFrame 25に現れます。

#### 12.2.2 サンプルから動画を生成

11.1〜11.7の環境を準備します。モデルと約95 GiBのHDF5をダウンロードする工程は省略できます。動画のエンコードにはFFmpegを使い、PATHにない場合は imageio-ffmpeg を利用します。

```bash
cd /opt/LeWM-SO101
source /opt/uvenv/lewm-so101/bin/activate
mkdir -p logs
set -o pipefail

time python -u scripts/02_LeWM_Cube_Replay.py \
    --source examples/step01 \
    --gl egl \
    --fps 5 \
    2>&1 | tee logs/02.log
```

自分でSTEP01を実行した場合は、`--source` に `results/step01/` 配下の実験IDまたは出力ディレクトリを指定します。`--fps` は動画の再生速度を決めます。シミュレーションの指令列は変わりません。

#### 12.2.3 出力ファイル

サンプルを使った場合の出力先は `results/step02/step01/<timestamp>/` です。実行ごとにディレクトリが作成されます。

| ファイル | 内容 |
|---|---|
| comparison_full.mp4 | 左右比較動画（896 × 520、H.264） |
| initial.png | 初期姿勢（Frame 0） |
| branch.png | MPC開始時の姿勢（Frame 24） |
| final.png | 最終姿勢（Frame 49） |
| mpc_frames.npy | 右画面の元画像50枚。前半のExpert区間を含む |
| relative_full.csv | STEP01から引き継いだ全区間の相対手先軌道 |
| summary.json | MuJoCoのバージョン、フレーム数、再生誤差、最終上昇量 |

直前の実行ログから出力先を取得し、評価値を確認できます。ffprobe がある場合は動画のフレーム数と長さも確認します。

```bash
OUT=$(awk '/^OUTPUT / {print $2}' logs/02.log | tail -1)
cat "$OUT/summary.json"
if command -v ffprobe >/dev/null; then
    ffprobe -v error -select_streams v:0 \
        -show_entries stream=nb_frames,duration \
        -of default=noprint_wrappers=1 "$OUT/comparison_full.mp4"
fi
```

#### 12.2.4 再現性の評価

Episode 109、Seed 42、EGLでの実行結果です。位置誤差は各フレームの再生位置とSTEP01の対応する保存位置とのユークリッド距離をmmに換算し、全50フレームの最大値を求めました。

| 評価項目 | Expert | LeWM MPC |
|---|---:|---:|
| 手先位置の最大再現誤差 | 0.000 mm | 0.000 mm |
| Cube位置の最大再現誤差 | 0.000 mm | 0.000 mm |
| Cubeの最終上昇量（Frame 49 − Frame 24） | 245.026 mm | 233.076 mm |

両系列とも、保存指令から各自の位置軌道を再現できました。**0.000 mmは同じ系列を再生したときの誤差です。** ExpertとMPCの最終上昇量には約11.95 mmの差があります。姿勢や画像の完全一致、異なる実行環境での一致は今回の評価に含めていません。

<a id="step03"></a>

### 12.3 STEP03 — SO-101への軌道転移

[初期姿勢](examples/step03/initial_pose.png) · [評価結果](examples/step03/summary.json)

STEP02の `relative_full.csv` からFrame 24を基準にしたXZ変位を取り出し、ID2〜4の逆運動学を解きます。ID1・5・6の目標は固定します。左側のUR5e画像には `mpc_frames.npy` を使います。

```bash
cd /opt/LeWM-SO101
source /opt/uvenv/lewm-so101/bin/activate
mkdir -p logs
set -o pipefail
python -u scripts/03_SO101_Retarget.py --source examples/step02 --gl egl --seconds 0.2 2>&1 | tee logs/03.log
```

元の50フレームを補間し、25 fpsで246フレームを出力します。目標の手先高さは初期89.43 mm、Frame 24で38.46 mm、最終84.75 mmです。Cubeを置く前に下降と上昇を確認できます。

| 指標 | 公開用環境の結果 |
|---|---:|
| 採用縮尺 | 0.20 |
| 最大IK位置誤差 | 0.196 mm |
| 最大姿勢偏差 | 4.620° |
| 最大関節変化 | 3.007° |
| 追従誤差 RMSE / 最大 | 0.138 / 0.275 mm |

`scale_search.csv` に各候補の評価、`ik.csv` にSTEP04への入力、`initial_angles.csv` と `joint_angles.csv` に初期角度と時系列を保存します。正面・側面・上面は `initial_front.png`、`initial_side.png`、`initial_top.png` で確認できます。

<a id="step04"></a>

### 12.4 STEP04 — Cubeの把持と持ち上げ

**YouTube**　<https://youtu.be/v0cVruJvnd0> · [評価結果](examples/step04/summary.json)

STEP03の `ik.csv` と `summary.json` を読み、Cubeに合わせて把持位置と初期姿勢を再計算します。接近・上昇には転移したXZ軌道を使い、開閉と保持のタイミングはスクリプトで指定します。

```bash
python -u scripts/04_SO101_Grasp.py --source examples/step03 \
    --cube-mm 50 --mass-g 50 --x 210 --platform-mm 0 --gl egl 2>&1 | tee logs/04.log
```

Cubeの中心は (210, 0, 25) mm、質量は仮定値50 gです。ID6の開き目標は1.15 rad、閉じ目標は0.35 radです。比較動画ではSO-101固有の開閉・保持中にUR5e画像を一時停止します。

| 指標 | 結果 |
|---|---:|
| 最大 / 最終上昇量 | 40.960 / 39.978 mm |
| 保持中の最低上昇量 | 39.978 mm |
| 保持中の両指接触率 | 100% |
| 保持中の支持面接触率 | 0% |
| 動作時間 | 12.8秒 |
| 把持判定 | `held: true` |

保持中の最低上昇量が目標上昇量の70%以上（今回32.40 mm以上）、両指接触率が90%以上、支持面への接触がゼロのときに成功と判定します。

<a id="step05"></a>

### 12.5 STEP05 — 相対関節角度と軌道圧縮

**YouTube**　<https://youtu.be/BwfXN69oOCA> · [角度グラフ](examples/step05/relative_angles.png) · [キーフレーム](examples/step05/keyframes.csv)

```bash
python -u scripts/05_SO101_Relative.py --source examples/step04 --tol 0.25 2>&1 | tee logs/05.log
```

STEP04の `joint_angles.csv`、`initial_angles.csv`、`ik.csv`、`summary.json` を使用します。各フェーズの境界と目標角度の方向転換点を残し、線形補間の最大誤差が許容値に収まるように点を追加します。

| 指標 | 結果 |
|---|---:|
| 元のサンプル数 → キーフレーム数 | 2,561 → 50 |
| データ点削減率 | 98.05% |
| 許容誤差 / 最大復元誤差 | 0.250° / 0.223° |

`full_relative.csv` は全サンプル、`keyframes.csv` は圧縮後の同時目標です。`ctrl` は目標、`sim` はシミュレーションで実現した角度を示します。`delta` は同じ表の前行との差、`from_start` は初期位置との差です。

0.223°は目標角度を復元したときの誤差です。`source_held` はSTEP04の判定を引き継いでいます。STEP10では同時関節版を試しました。

<a id="step06"></a>

### 12.6 STEP06 — ID6の角度と開口幅

**YouTube**　<https://youtu.be/q73qahuCVXM> · [角度対応表](examples/step06/mapping.csv) · [測定位置](examples/step06/angles.png)

```bash
python -u scripts/06_SO101_GripperMapping.py --source examples/step05 2>&1 | tee logs/06.log
```

STEP05の全サンプルとキーフレームを読み、MuJoCoモデルの順運動学で開口幅を算出します。`tip_gap_mm` は両指の先端球の中心線上で測った表面間距離、`pad_min_signed_mm` は選択した指先の衝突形状間の最小符号付き距離です。

| フェーズ終了時 | ID6目標角度 | ID6実現角度 | 先端間 mm | パッド間 mm |
|---|---:|---:|---:|---:|
| INITIAL | 41.692° | 41.692° | 70.622 | 64.042 |
| OPEN | 65.890° | 65.905° | 99.304 | 84.350 |
| APPROACH | 65.890° | 65.890° | 99.287 | 84.340 |
| DESCEND | 65.890° | 65.890° | 99.287 | 84.340 |
| CLOSE | 20.054° | 29.839° | 55.341 | 51.507 |
| GRIP | 20.054° | 29.372° | 54.726 | 50.998 |
| LIFT | 20.054° | 27.137° | 51.769 | 48.559 |
| HOLD | 20.054° | 27.057° | 51.662 | 48.471 |

モデルの関節範囲を走査した先端間距離は2.626〜131.859 mm、今回の動作中は51.662〜99.304 mmでした。STEP07で取得した実機の無負荷測定範囲は4〜130 mmです。保持時はCubeとの接触により、閉じ目標と実現角度が異なります。

`mapping.csv` に角度ごとの幅、`phases.csv` にフェーズ終了値、`keyframe_gaps.csv` に目標角度・実現角度それぞれの幅を保存します。

<a id="pipeline"></a>

### 12.7 STEP02〜06を続けて実行する

第11章の11.1〜11.7を済ませた環境で、以下をまとめてBashに貼り付けます。STEP01の公開サンプルから開始し、各コマンドが出力したディレクトリを次へ渡します。STEP04の比較画像にも今回のSTEP02の出力を指定します。

```bash
(
set -eo pipefail
cd /opt/LeWM-SO101
source /opt/uvenv/lewm-so101/bin/activate
mkdir -p logs

run_step() {
    local num="$1"
    shift
    python -u "$@" 2>&1 | tee "logs/$num.log"
    OUT=$(sed -n -e 's/^OUTPUT //p' -e 's/^STEP 05 OFFLINE COMPLETE //p' "logs/$num.log" | tail -1)
    test -f "$OUT/summary.json"
}

run_step 02 scripts/02_LeWM_Cube_Replay.py --source examples/step01 --gl egl --fps 5
frames="$OUT/mpc_frames.npy"
run_step 03 scripts/03_SO101_Retarget.py --source "$OUT" --gl egl --seconds 0.2
run_step 04 scripts/04_SO101_Grasp.py --source "$OUT" --frames "$frames" \
    --cube-mm 50 --mass-g 50 --x 210 --platform-mm 0 --gl egl
python -c 'import json,sys; sys.exit(0 if json.load(open(sys.argv[1]))["held"] else "STEP04 grasp failed")' "$OUT/summary.json"
run_step 05 scripts/05_SO101_Relative.py --source "$OUT" --tol 0.25
run_step 06 scripts/06_SO101_GripperMapping.py --source "$OUT"
cat "$OUT/phases.csv"
)
```

<a id="step07"></a>

### 12.8 STEP07 — SO-101実機のグリッパー開口幅を測定・換算する

[測定データ](examples/step07/measurements.csv) · [解析コード](scripts/07_SO101_Calibration.py) · [評価結果](examples/step07/summary.json)

**実測済みデータから解析だけを再現する場合は、12.8.3へ進んでください。** 実機への接続、学習済みモデル、Expertデータセットは不要です。

#### 12.8.1 ThinkPadでの無負荷測定

SO-101にCubeを挟まず、ID6の読取値とグリッパー先端の内側同士の距離を記録しました。ID1〜5の単位は度、ID6の単位はLeRobotのポイントです。

| ファイル | 役割 |
|---|---|
| [hardware/1.test_motor.py](hardware/1.test_motor.py) | 今回使用した対話式の相対移動と位置表示 |
| [hardware/2.test_motor.py](hardware/2.test_motor.py) | 単関節JSONを保持目標から累積して実行 |
| [hardware/3.test_motor.py](hardware/3.test_motor.py) | 同時関節JSONLを保持目標から累積して実行 |
| [hardware/hw_requirements.txt](hardware/hw_requirements.txt) | ThinkPadの環境記録。EC2用の requirements.txt とは別管理 |

測定にはThinkPadの既存の `lerobot` 仮想環境を使用しました。実験機のポートは `/dev/ttyACM0`、ロボットIDは `takeo_so101` です。別の機体では接続先と機体固有の較正設定を確認してください。実機環境の新規構築は未検証です。

> 実機用スクリプトは全軸のトルクを切り替えます。ID6のみを選んでもアームの姿勢が変わることがあります。落下を防ぐ支持を用意し、手や測定器を指の可動域に入れずに測定します。

今回の起動コマンド（ThinkPad、実機接続あり）

```bash
cd ~/lerobot
python 1.test_motor.py
```

1. 初期状態を記録し、メニューで動作確認の `1`、モーターIDの `6` を選択しました。
2. 開く方向は主に＋5ポイント、閉じる方向は主に−5ポイントずつ移動し、閉じ側の終端付近では刻みを小さくしました。入力値はその時点の読取位置からの相対量です。
3. 各動作後、約2秒後に表示される `AFTER` の `gripper.pos` と先端開口幅を記録しました。例えば目標5.00ポイントに対し、実測4.83ポイント、開口幅13 mmでした。換算には実測値を採用しました。
4. 開く方向と閉じる方向を各1回測定しました。終了操作はメニューの `2`（トルクOFF指令）です。

#### 12.8.2 採用した測定値と除外した記録

[STEP06の記入用テンプレート](examples/step06/step07_template.csv) と同じ4列で保存しました。行を追加する場合は、開く方向は昇順、閉じる方向は降順に並べます。

```csv
direction,point_readback,tip_gap_mm,notes
manual,,0,reference
opening,0.00,4,measured
opening,4.83,13,measured
```

| 方向 | 採用点数 | 読取値（測定順） | 先端開口幅 |
|---|---:|---:|---:|
| Opening | 18 | 0.00 → 79.35 | 4 → 130 mm |
| Closing | 19 | 79.28 → 0.28 | 129 → 4 mm |

合計37点を解析しました。手動で完全に閉じたときの0 mmは機械的な参考値です。プログラム上の0.00ポイントでは4 mmでした。閉じ始めの83.89ポイントに対する130 mmは推定値です。この2行は補間から除外しました。130 mmは今回確認した最大の実測値で、機械的な限界は確定していません。

#### 12.8.3 EC2で換算表とグラフを再生成する

`examples/step07/measurements.csv` を入力に使います。次のコマンドでは、STEP06の出力2件もそろっていることを確認し、同じディレクトリに解析結果を再生成します。既存の解析結果は上書きされます。

```bash
(
set -eo pipefail
cd /opt/LeWM-SO101
source /opt/uvenv/lewm-so101/bin/activate
mkdir -p logs
test -s examples/step07/measurements.csv
test -s examples/step06/phases.csv
test -s examples/step06/keyframe_gaps.csv
python -u scripts/07_SO101_Calibration.py 2>&1 | tee logs/07.log
cat examples/step07/summary.json
cat examples/step07/phase_reference.csv
wc -l examples/step07/keyframe_reference.csv
)
```

今回のSTEP05は50キーフレームなので、最後の行数はヘッダーを含めて51行が期待値です。解析コード単体では `phases.csv` がないと組み込みの参考値を使い、`keyframe_gaps.csv` がないとキーフレーム換算表の生成を省略します。

#### 12.8.4 開閉方向の差

![ID6の実測ポイントと先端開口幅、同一ポイントでの閉じ方向と開き方向の差](examples/step07/calibration.png)

開閉方向では測定したポイントが少しずれています。両方向で共通する0.28〜79.28ポイントに絞り、どちらかで測定した35点に対して、それぞれの開口幅を区分線形補間しました。グラフ下段は同じポイントにおける「閉じる方向の幅 − 開く方向の幅」です。

| 評価項目 | 結果 |
|---|---:|
| 開閉差の絶対値の平均 | 0.928 mm |
| 開閉差の絶対値の最大 | 2.333 mm |
| 50 mm相当の読取値（開く方向） | 25.1487ポイント |
| 50 mm相当の読取値（閉じる方向） | 25.3600ポイント |
| 50 mmでの方向差 | 0.2113ポイント |

例えば閉じる方向の50 mmは、43 mmで21.72ポイント、52 mmで26.40ポイントという実測値から求めました。小数桁は補間計算の表示精度です。手作業による読み取りの不確かさは約±1〜2 mmと見積もっています。各方向1回の測定のため、機械的な遊びと測定ばらつきの寄与は分離できません。

#### 12.8.5 STEP06との対応とSTEP08への引き継ぎ

下表はSTEP06の先端開口幅（表示値）を、実機の無負荷曲線で逆引きした参考値です。例えばシミュレーションで開いたときの99.304 mmは、実機で開く方向の約57.06ポイントに相当します。

| フェーズ | SIM先端開口幅（mm） | Opening（ポイント） | Closing（ポイント） |
|---|---:|---:|---:|
| INITIAL | 70.622 | 37.18 | 38.28 |
| OPEN | 99.304 | 57.06 | 56.97 |
| APPROACH | 99.287 | 57.05 | 56.96 |
| DESCEND | 99.287 | 57.05 | 56.96 |
| CLOSE | 55.341 | 28.23 | 28.64 |
| GRIP | 54.726 | 27.87 | 28.23 |
| LIFT | 51.769 | 26.17 | 26.28 |
| HOLD | 51.662 | 26.11 | 26.22 |

**この表の値は、同じ開口幅に対応する絶対位置の推定値です。** STEP09では換算後の差分を指令に使います。開口幅だけから把持力は決まりません。

| examples/step07/ のファイル | 内容 |
|---|---|
| measurements.csv | 手動全閉と推定値を含む元記録 |
| opening.csv、closing.csv | 方向別に抽出した実測値 |
| direction_gap.csv | 35点での開閉差 |
| lookup.csv | 開口幅4〜130 mmを1 mm刻みで逆引き。方向別の測定範囲外は空欄 |
| phase_reference.csv | STEP06のフェーズ別換算表 |
| keyframe_reference.csv | STEP06のキーフレーム別換算表。上記コマンドで行数を確認 |
| calibration.png、summary.json | 開閉曲線と定量評価 |

---

<a id="step08"></a>

### 12.9 STEP08 — 手動操作で把持できる姿勢を記録

[実験記録](examples/step08/README.md) · [測定値](examples/step08/measurements.csv) · [写真](examples/step08/photos/)

ThinkPadから `1.test_motor.py` を使い、50 mm角の木製Cubeへの接近、把持、持ち上げ、解放を手動で試しました。少し持ち上げてから再び閉じる操作を交え、約29 mmの持ち上げを目視と手計測で確認しました。この値は概算です。

| 実機の状態 | ID1 ° | ID2 ° | ID3 ° | ID4 ° | ID5 ° | ID6 pt |
|---|---:|---:|---:|---:|---:|---:|
| 開始 | −1.80 | −6.24 | 17.71 | 101.98 | −84.70 | 67.21 |
| 閉じる直前 | −1.80 | 3.16 | 35.82 | 81.76 | −87.87 | 67.21 |
| 持ち上げ時 | −1.80 | 3.52 | 17.63 | 86.68 | −88.04 | 33.43 |

STEP09ではこの記録を姿勢と観測範囲の比較に使います。手動の再把持操作は転移軌道に追加していません。支持台の高さが開始時と終了時で25 mm異なったため、復帰時の高さの差は補正に使っていません。

<a id="step09"></a>

### 12.10 STEP09 — EC2で実機用の相対指令を生成

[変換コード](scripts/09_SO101_SimToReal.py) · [Trial001](examples/step09/trial001/) · [Trial002](examples/step09/trial002/) · [Trial003](examples/step09/trial003/)

STEP05の50キーフレームからID1〜5の制御角度の差分を取り、ID6はSTEP06の指先開口幅をSTEP07の開閉方向別の表でポイントに換算してから差分を取ります。無負荷での開口幅から把持力は推定できません。Frame 0は差分の基準で、実機を初期姿勢に移動する指令は含みません。今回のID6初期参考値は38.285 pt（開口幅70.623 mm）です。

各区間で上限を超える軸がある場合、全軸を同じ分割数で補間します。JSONLは1行で6軸の差分を表し、0の軸は直前の目標を維持します。JSONは各区間の非ゼロ差分をID昇順で1件ずつ並べます。両形式の累積目標はキーフレームごとに照合しています。途中で通る姿勢や所要時間は異なります。

| 試行 | 角度上限 | ID6上限 | JSONL行数 | JSON命令数 | 用途 |
|---|---:|---:|---:|---:|---|
| Trial001 | 15° | 15 pt | 50 | 127 | 補正前の基準 |
| Trial002 | 2° | 15 pt | 62 | 175 | 分割幅の比較 |
| Trial003 | 2° | 15 pt | 62 | 175 | Trial002の実測を使った補正候補。実機未検証 |

#### オフラインで再生成する

リポジトリ直下でPython 3.10以降を使用します。出力先は `results/step09/trialNNN/` です。既存の出力がある場合は停止します。再生成時にその出力を置き換える場合だけ `--replace` を追加してください。

```bash
python -u scripts/09_SO101_SimToReal.py --trial 1 --max-deg 15 --max-gripper 15
python -u scripts/09_SO101_SimToReal.py --trial 2 --max-deg 2 --max-gripper 15
```

| 保存ファイル | 内容 |
|---|---|
| sequential.json / simultaneous.jsonl | 単関節指令 / 同時関節指令 |
| converted_trajectory.csv / timeline.csv | 変換後の軌道、元の時刻と命令番号の対応 |
| calibration.json / calibration_report.json | 変換条件、ハッシュ、整合性と総移動量 |
| outside_observed.csv | STEP08観測範囲と比較した軸別の超過量 |

Trial002では50フレーム中40フレームがSTEP08の観測範囲外でした。これは比較用の値であり、機械的な限界や衝突判定には使っていません。

<a id="step10"></a>

### 12.11 STEP10 — SO-101実機での評価

[単関節版](hardware/2.test_motor.py) · [同時関節版](hardware/3.test_motor.py) · [Trial002の実機ログ](examples/step09/trial002/hardware/feedback.json)

ThinkPadで同時関節版を使用しました。両プレーヤーともトルクON直前の保持目標を起点に差分を累積します。支柱撤去後の実測値も別に記録します。次のコマンドは機器に接続せずに指令を確認します。

```bash
python hardware/2.test_motor.py examples/step09/trial002/sequential.json
python hardware/3.test_motor.py examples/step09/trial002/simultaneous.jsonl
```

実機モードは `--live` を指定し、1でSTEP、2でAUTOを選びます。支持・接続確認、現在位置の保持、支柱撤去後の確認、実行、再支持、トルクOFF確認の順です。待機時間は既定で1命令2秒です。元のシミュレーション時間は再現していません。記録は入力ファイルの親ディレクトリの `runs/<制御方式>/<実行時刻>/` に出力します。

| 実験 | 観察結果 |
|---|---|
| [Trial001（YouTube）](https://youtu.be/XNpXB_gZ7dE) | Cubeに到達し、端を挟んだ後、持ち上げ中に滑落 |
| 高い初期姿勢 | Cubeの上でグリッパーが閉じ、空振り |
| [Trial002（YouTube）](https://youtu.be/n1RQuhD1fZk)・低い初期姿勢 | 下降時に干渉の疑い。最終的に持ち上げを目視確認。高さは未計測 |

**同じTrial002のJSONLでも初期姿勢によって結果が変わりました。** トルクON後のID2・ID3は高い姿勢で −13.19°・2.86°、低い姿勢で +1.58°・11.82°でした。初期条件が異なるため、分割幅を小さくした効果だけを取り出すことはできません。

> **実機試験時の異常**　低い姿勢の試行では62件の移動後の読取値を取得しましたが、終了時にID6のトルクOFF書き込みで `Overload error` が発生しました。全軸のトルクOFFは確認できていません。プレーヤーに机との衝突検出や把持力制御はありません。実機試験はここで終了し、過負荷の原因調査と初期姿勢の再現を次の課題としました。

#### Trial003 — 実測を反映した補正候補の作成（EC2、実機未実行）

STEP10のログをSTEP09に戻して計算しました。対象はTrial002の低い姿勢での実行 `1798580316782078850` です。元の指令と `feedback.json` のハッシュを照合し、62件の送信前後の記録を使用しました。

初期姿勢の違いが手先の移動に及ぼす影響を調べるため、開始位置の差と、開始後に実際に動いた量の差を分けました。ID1〜5はSTEP08の初期姿勢、ID6はSTEP09のFrame 0換算値を比較基準にしています。

| 支柱撤去後の実測 − 基準 | ID1 | ID2 | ID3 | ID4 | ID5 | ID6 |
|---|---:|---:|---:|---:|---:|---:|
| 初期差 | −0.178° | +7.910° | −5.974° | −0.266° | +0.173° | −4.786 pt |

補正対象は **ID2・3・4の開始時からの相対移動角度** です。各キーフレームで次の計算を行いました。

1. 実機の相対移動量 ＝ その時点の実測角度 − 支柱撤去後の開始角度
2. 移動誤差 ＝ 元のシミュレーション由来の相対目標 − 実機の相対移動量
3. Trial003の相対目標 ＝ Trial002の相対目標 ＋ 0.2 × 移動誤差

元の目標が変化しない区間では直前の補正量を維持します。初期角度の差は直接加算せず、手先高さの差をmm単位で補正する処理もありません。関節の追従誤差には重力や接触なども影響し得るため、初期姿勢だけが原因とは断定できません。

```bash
python -u scripts/09_SO101_SimToReal.py \
    --trial 3 --max-deg 2 --max-gripper 15 \
    --feedback examples/step09/trial002/hardware/feedback.json \
    --apply-feedback --ids 2,3,4 --rate 0.2
```

分析だけを行う場合は未使用の試行番号を指定し、最後の行と直前の行末のバックスラッシュを省きます。中断ログは分析のみ可能です。

| 関節の総移動量 | Trial002 | Trial003 |
|---|---:|---:|
| ID2 | 32.004° | 33.130° |
| ID3 | 18.586° | 20.070° |
| ID4 | 40.763° | 41.056° |
| ID6 | 52.051 pt | 52.051 pt |

[誤差集計](examples/step09/trial003/feedback_analysis.json) · [命令別誤差](examples/step09/trial003/feedback_errors.csv) · [補正条件](examples/step09/trial003/correction_report.json) · [フレーム別補正量](examples/step09/trial003/correction.csv)

Trial003は50フレームの累積指令の一致を確認した段階です。把持や過負荷の改善は未評価です。

---

## 13. 現在の制約と今後の課題（Limitations and Future Work）

### 13.1 現在の制約

- Expert初期軌道および目標画像への依存
- グリッパー閉鎖動作の個別設計
- Cube初期位置および姿勢の制約
- XZ平面への軌道投影
- ロボット機構の違いによる軌道縮尺の制約
- 単一実験条件における評価
- 実機の初期姿勢にばらつきがあり、把持成功率は未確定

### 13.2 今後の課題

- 実機とシミュレーションの関節角度の対応付け
- グリッパー開閉の反復測定と、Cube接触時の開口幅・保持性能の評価
- Frame 0の固定指先下端の高さ（モデル上で机面から約67 mm）、傾き、開口幅、Cubeの位置をそろえ、過負荷の原因を検証
- 実機における重力、摩擦、バックラッシュの影響の評価
- 異なるCubeサイズおよび初期位置への汎化性能
- Sim-to-Realにおける動作精度の評価
- 複数試行による成功率の定量評価

---

## 14. References

### LeWorldModel

LeWorldModel: Stable End-to-End Joint-Embedding Predictive Architecture from Pixels

- https://github.com/lucas-maes/le-wm

### Pretrained Model

- https://huggingface.co/quentinll/lewm-cube

### Expert Dataset

- https://huggingface.co/datasets/quentinll/lewm-cube

### MuJoCo

- https://github.com/google-deepmind/mujoco

### MuJoCo Menagerie

- https://github.com/google-deepmind/mujoco_menagerie
- https://github.com/google-deepmind/mujoco_menagerie/tree/main/robotstudio_so101

### Hugging Face LeRobot

- https://github.com/huggingface/lerobot

### uv — Python Package Manager

- https://github.com/astral-sh/uv

### Course

- [東京大学 松尾・岩澤研究室 Physical AI 2026 応用編2 エンジニアリング](https://weblab.t.u-tokyo.ac.jp/lecture/course-list/physical-ai/advanced2/)

---

## 15. Acknowledgements

本プロジェクトでは、LeWorldModel、MuJoCo、
MuJoCo Menagerie、Hugging Face LeRobotをはじめとする
オープンソースプロジェクトを活用しています。

各研究者、開発者およびコミュニティに感謝いたします。

また、Physical AIについて学ぶ機会を提供してくださった
東京大学 松尾・岩澤研究室および講座関係者の皆様に感謝いたします。

本リポジトリは受講者による自主的な最終課題プロジェクトであり、
東京大学および松尾・岩澤研究室の公式リポジトリではありません。

---

## 16. Author

**Takeo Shibata**

- GitHub: [@takeofuture](https://github.com/takeofuture)

Physical AI 2026 — Advanced Course 2  
Final Project

---

## 17. License

The original code and documentation developed for this project
are released under the MIT License.

Third-party software, pretrained models, datasets and robot assets
remain subject to their respective licenses and terms of use.

See [LICENSE.md](LICENSE.md) for details.

---

Copyright © 2026 Takeo Shibata

---

<a id="extra-01f"></a>

## 18. 提出後の追加実験（2027/01/02）｜STEP01A〜F

> 最終課題の提出後に、UR5eのシミュレーションで行った追加実験です。提出時のSTEP01〜10の結果はそのまま残しています。今回の軌道はSO-101のシミュレーションおよび実機では未検証です。

### 18.1 何を試したか

学習済みLeWMを追加学習せずに使い、手先の開始位置、Cubeの配置、目標位置、一辺の長さを変えたときに、どこまで動作を計画できるか調べました。実機で使うCubeに合わせ、D以降は一辺を50 mmにしました。

| STEP | 変更した条件（単位 mm） | 観察した結果 |
|---|---|---|
| A | 手先の開始位置を (250, −200, 300) に変更 | 斜めから接近して持ち上げた。目標付近で上下動が残った。 |
| B | Cubeの初期Yを −150、−70 に変更 | −150では把持に失敗し、−70では把持できた。 |
| C | 搬送先のYを +40、+60、+70、+80 に変更 | +70では途中で落下し、+80では搬送できた。短距離でも失敗があった。 |
| D | 一辺を40から50に変更 | 50でも把持・持ち上げを確認した。 |
| E | A〜Dの設定項目を同時に変更 | 50のCubeを持ち上げて搬送できた。手先の振動が残った。 |
| F | Eに下降・解放・退避を追加 | 設置後の位置誤差は21.51 mm。目標の15 mm以内には届かなかった。 |

A〜Eは各試行での観察記録です。複数シードでの成功率は未評価です。**追加実験の保存例は[STEP01F](examples/step01F/)のみ**です。

### 18.2 STEP01F ｜ Pick and Place

手先を (280, −150, 270) mm から動かし、Cubeの中心を (500, −30, 25) mm から (480, 50, 25) mm へ移します。搬送時の中心高さは150 mmです。今回は設置後に上方へ退避するまでを対象とし、初期位置への復帰は省きました。

スクリプトで生成した参照動作（Reference）の画像をLeWMで潜在表現に変換します。MPCでは、CEMで探索した手先のXYZ動作候補について未来の潜在表現を予測し、参照画像に近い候補を選びます。グリッパーの開閉時刻はスクリプトで指定しています。

[比較動画（左 Reference／右 LeWM MPC）](examples/step01F/comparison.mp4) · [実行設定](examples/step01F/config.json) · [参照結果](examples/step01F/reference.json) · [推論結果](examples/step01F/mpc.json) · [推論軌道](examples/step01F/mpc_states.csv) · [計画ログ](examples/step01F/planning.json)

| 指標 | Reference | LeWM MPC |
|---|---:|---:|
| 最大持ち上げ量 | 123.15 mm | 139.75 mm |
| 搬送・保持終了時のCube位置誤差 | 3.53 mm | 9.32 mm |
| 設置後の最後の5ステップでの最大位置誤差 | 1.11 mm | 21.51 mm |
| 総合判定 | 成功 | 未達（placed = false） |

下降終了時にはCubeが目標から15 mm以内にありましたが、最終位置は (492.83, 67.26, 24.96) mm でした。解放から退避までのどの時点でずれたかは、手先とCubeの軌道を比較して検証します。手先の最終Yも参照値 +50.58 mm に対して −319.25 mm と大きく外れました。判定項目の `stable` はCubeの静止を示すため、退避後の手先の安定性は別途評価する必要があります。

### 18.3 再実行

[再現手順](#reproduction)のSTEP01と同じ環境・データセット・学習済み重みを使用します。リポジトリ直下で実行してください。位置と一辺の単位はmです。[共通処理](scripts/lewm_xyz.py)の既定シードは42です。

```bash
python -u scripts/01A_RobotStart.py --robot-start 0.25 -0.20 0.30 --fps 15
python -u scripts/01B_CubeStart.py --cube-start 0.50 -0.07 --fps 15
python -u scripts/01C_CubeGoal.py --cube-goal 0.48 0.08 0.15 --fps 15
python -u scripts/01D_CubeSize.py --cube-size 0.05 --fps 15
python -u scripts/01E_Combined.py --robot-start 0.28 -0.15 0.27 \
    --cube-start 0.50 -0.03 --cube-goal 0.48 0.05 0.15 --cube-size 0.05 --fps 15

# Fの保存例と同じ条件。設置時の中心高さは一辺の半分。
python -u scripts/01F_PickAndPlace.py \
    --robot-start 0.28 -0.15 0.27 \
    --cube-start 0.50 -0.03 \
    --cube-goal 0.48 0.05 0.025 \
    --lift-height 0.15 --cube-size 0.05 \
    --no-return-home --seed 42 --fps 15
```

Fの出力先は `results/step01F/<実行ID>/` です。保存例の実行IDは `1798914161732220844` です。参照動作のみを確認する場合は `--reference-only` を追加します。

### 18.4 保存例の更新とGitへの反映（管理者向け）

以下は上記の試行を公開するための手順です。再実行した結果を使う場合は実行IDを変更してください。既存の保存例を上書きしないよう、新規ディレクトリにコピーします。

```bash
(
    set -eu
    src=results/step01F/1798914161732220844
    dst=examples/step01F
    files=(config.json phases.json reference.json mpc.json planning.json
           reference_states.csv reference_actions.csv mpc_states.csv mpc_actions.csv comparison.mp4)
    for f in "${files[@]}"; do test -s "$src/$f" || { echo "Missing: $src/$f"; exit 1; }; done
    mkdir -p examples
    mkdir "$dst"
    for f in "${files[@]}"; do cp "$src/$f" "$dst/"; done
    git add -- README.md scripts/01{A_RobotStart,B_CubeStart,C_CubeGoal,D_CubeSize,E_Combined,F_PickAndPlace}.py scripts/lewm_xyz.py
    for f in "${files[@]}"; do git add -f -- "$dst/$f"; done
    git diff --cached --stat
)
```

ステージ済みの変更がREADME、上記のPythonファイル7本、Fの保存例10点だけであることを確認してから、作業中のブランチに反映します。

```bash
git commit -m "Add post-submission LeWM experiments 01A–F and 01F pick-and-place example"
git push origin HEAD
```
