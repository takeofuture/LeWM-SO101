# LeWM-SO101

## Physical AI 2026 応用編2 最終課題

### 世界モデル LeWM による動作計画の異機種ロボット SO-101 への転移

**Cross-Embodiment Transfer of World Model Planning from LeWM to SO-101**

![Status](https://img.shields.io/badge/Status-Work%20in%20Progress-orange)
![Python](https://img.shields.io/badge/Python-3.10-blue)
![Simulation](https://img.shields.io/badge/Simulation-MuJoCo-green)
![Robot](https://img.shields.io/badge/Robot-SO--101-red)
![License](https://img.shields.io/badge/License-MIT-yellow)

> **Draft — 2026/12/27**
>
> 現在、世界モデルによる動作計画からSO-101への軌道変換、
> 物理シミュレーションによる把持実験まで完了しています。
>
> 第三者による再現環境の整備および実機への移植を進めています。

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

### 1.1 Key Results

| Experiment | Result |
|---|---:|
| LeWM Cube Lift | 233.11 mm |
| SO-101 Trajectory Tracking RMSE | 0.138 mm |
| SO-101 Cube Lift | 39.98 mm |
| Dual-Finger Contact during Hold | 100% |
| Trajectory Data Reduction | 98.05% |
| Additional Model Training | None |

> All results above are obtained from simulation.
> Physical robot validation is planned.

### 1.2 Demo

LeWMとSO-101の動作比較動画および物理把持シミュレーションを掲載予定です。

**Coming Soon**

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

    subgraph REAL["Sim-to-Real - Planned"]
        L[Physical Gripper Calibration]
        M[motor_steps.json]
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
    K -.-> L
    J -.-> M
    L -.-> M
    M -.-> N
    N -.-> O
    I -.-> O
```

実線は実施済みの処理、破線は今後実施予定の処理を示します。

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
| 実機制御（予定） | Hugging Face LeRobot |
| 深層学習フレームワーク | PyTorch |
| 数値計算 | NumPy / SciPy |
| 動画生成 | FFmpeg |
| 開発言語 | Python |
| 計算環境 | AWS EC2 / NVIDIA GPU |
| パッケージ管理 | uv |

---

## 6. 実験工程（Experimental Pipeline）

| STEP | 内容 | 状態 |
|---|---|---|
| 00 | 実験環境構築・再現環境整理 | 🔄 |
| 02 | 世界モデル構造の確認 | ✅ |
| 10 | LeWM Cubeモデル取得 | ✅ |
| 11 | Expertデータセット準備 | ✅ |
| 20v2 | LeWM推論・正面方向への姿勢補正 | ✅ |
| 20v2 Full | 元ロボットの全フレーム復元 | ✅ |
| 21 | SO-101への軌道変換・IK | ✅ |
| 21 Full | SO-101全フレームの軌道再現 | ✅ |
| 22 | Cube把持・持ち上げシミュレーション | ✅ |
| 23 | 相対関節角度抽出・軌道圧縮 | ✅ |
| 24 | グリッパー角度・開口幅変換 | ✅ |
| 25 | 実機グリッパーキャリブレーション | ⏳ |
| 26 | motor_steps.json生成・逐次動作SIM | ⏳ |
| 27 | Sim-to-Real実験・比較評価 | ⏳ |

- ✅ Completed
- 🔄 In Progress
- ⏳ Planned

STEP番号は研究開発時の実験番号を維持しています。
本リポジトリには、主要な実験結果の再現に必要なコードを収録する予定です。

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
| 実機指令変換（予定） | Joint Mapping / Calibration |

SO-101専用の追加学習は実施していません。

本研究では、学習済み世界モデルを利用した行動計画と、
ロボット固有の幾何学的・物理的制約を考慮した
動作変換を組み合わせています。

### 7.2 STEP20v2 — World Model Planning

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

### 7.3 STEP20v2 Full — Full Trajectory Reconstruction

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

### 7.4 STEP21 — Cross-Embodiment Transfer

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
| 1.00 | 1.984 mm | 90.21° | |
| 0.80 | 2.447 mm | 77.79° | |
| 0.60 | 3.173 mm | 60.09° | |
| 0.50 | 2.917 mm | 47.03° | |
| 0.40 | 1.931 mm | 31.52° | |
| 0.30 | 0.840 mm | 15.82° | |
| 0.20 | 0.109 mm | 2.45° | ✅ |

上記はFrame 24～49の軌道に対する縮尺探索の結果です。

選択した縮尺を使用し、STEP21 Fullで全フレームを再現します。

### 7.5 STEP22 — Physics-Based Grasping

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

接近・持ち上げ軌道にはSTEP21の変換結果を利用し、
グリッパーの開閉および保持動作は個別に設計しています。

### 7.6 STEP23 — Joint Angle Extraction and Compression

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

### 7.7 STEP24 — Gripper Mapping

MuJoCo上のグリッパー関節角度と、
グリッパーの開口幅との対応関係を算出します。

実機側のグリッパーポイントとシミュレーション角度を
開口幅（mm）という共通の物理量を介して変換するための準備です。

以下の2種類の距離を算出します。

- Tip Gap — グリッパー先端の衝突形状間の距離
- Pad Minimum — 指定した把持面の衝突形状間の最短距離

### 7.8 STEP25 — Physical Gripper Calibration（Planned）

実機SO-101のグリッパー開閉状態を測定し、
LeRobotのグリッパーポイントと開口幅の対応関係を取得します。

STEP24の結果と組み合わせて、
シミュレーションと実機の単位変換を行います。

### 7.9 STEP26 — Sequential Motion Generation（Planned）

シミュレーションで得られた関節軌道を、
実機側の動作形式に変換します。

- 各関節の相対移動角度への変換
- グリッパーの単位変換
- 複数関節の同時動作から逐次動作への変換
- 大きな移動角度の分割
- motor_steps.jsonの生成
- 逐次動作による再シミュレーション

### 7.10 STEP27 — Sim-to-Real Evaluation（Planned）

生成された動作指令を実機SO-101に適用し、
シミュレーション結果との比較評価を行います。

評価項目として以下を予定しています。

- 関節角度の追従誤差
- 手先位置の変化
- Cubeへの接近精度
- 把持動作の再現性
- Cubeの持ち上げ高さ
- シミュレーションと実機の動作比較

---

## 8. 実験結果（Experimental Results）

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

上記はSTEP21 Fullの全フレームを対象とした評価結果です。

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

STEP22の物理シミュレーション結果を示します。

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
LeRobotのグリッパーポイントへの換算はSTEP25以降で行います。

### 8.5 軌道圧縮

| 評価項目 | 結果 |
|---|---:|
| 元サンプル数 | 2,561 |
| 圧縮後キーフレーム数 | 50 |
| データ点削減率 | 98.05% |
| 許容誤差 | 0.25° |
| 最大復元誤差 | 0.223° |

圧縮後のキーフレームは複数関節の同時動作を表しています。
実機用の逐次動作への変換は今後実施します。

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

## 9. デモ動画（Demonstrations）

実験動画、比較画像および関節角度のグラフを順次掲載予定です。

| STEP | Video | Status |
|---|---|---|
| 20v2 | LeWM Cube Manipulation | 掲載準備中 |
| 20v2 Full | Full Trajectory Replay | 掲載準備中 |
| 21 | UR5e vs SO-101 | 掲載準備中 |
| 21 Full | Full Trajectory Retargeting | 掲載準備中 |
| 22 | SO-101 Cube Grasp and Lift | 掲載準備中 |
| 23 | Joint Angle Visualization | 掲載準備中 |
| 24 | Gripper Mapping | 掲載準備中 |
| 26 | Sequential Motion Simulation | 実験予定 |
| 27 | Simulation vs Real Robot | 実験予定 |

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

本リポジトリのディレクトリ構成（予定）を示します。

```text
LeWM-SO101/
├── README.md
├── LICENSE
├── .gitignore
├── requirements.txt
├── setup.sh
├── reproduce.py
│
├── scripts/
│   ├── 02_LeWM_Model_Inspection.py
│   ├── 10_LeWM_Cube.py
│   ├── 11_LeWM_Cube_Expert.py
│   ├── 20v2_LeWM_Cube_Front_Y0.py
│   ├── 20v2_LeWM_Full.py
│   ├── 21_SO101_Retarget.py
│   ├── 21_SO101_Full_v2.py
│   ├── 22_SO101_Cube_Grasp.py
│   ├── 23_SO101_Relative.py
│   └── 24_SO101_GripperMapping.py
│
├── external/
│   ├── le-wm/
│   └── mujoco_menagerie/
│       └── robotstudio_so101/
│
├── checkpoints/
│   └── hf_cube/
│
├── datasets/
│
├── results/
│   ├── step10/
│   ├── step11/
│   ├── step20v2/
│   ├── step20v2_full/
│   ├── step21/
│   ├── step21_full/
│   ├── step22/
│   ├── step23/
│   └── step24/
│
├── examples/
├── logs/
└── docs/
```

### 10.3 External Dependencies

| Repository | Purpose |
|---|---|
| [LeWorldModel](https://github.com/lucas-maes/le-wm) | 世界モデル・推論 |
| [MuJoCo](https://github.com/google-deepmind/mujoco) | 物理シミュレーション |
| [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie) | SO-101ロボットモデル |
| [LeRobot](https://github.com/huggingface/lerobot) | 実機制御・実機観測（予定） |

学習済みモデルおよび大容量データセットは、
外部の配布元から取得する構成とします。

---

## 11. 環境構築（Installation）

本プロジェクトでは、Pythonのパッケージ管理および仮想環境管理に
[uv](https://github.com/astral-sh/uv) を使用します。

以下はAWS EC2（Ubuntu 24.04）における環境構築手順です。

`/opt` および `/usr/local/bin` への書き込み権限がある環境を想定しています。

### 11.1 uvのインストール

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

``` py
```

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
> 本リポジトリをクローンした後、上記のダウンロード手順を実行してください。

### 11.10 環境の再起動時

EC2の再起動後やSSHで再接続した場合は、
以下のコマンドで作業環境に復帰できます。

```bash
source /opt/uvenv/lewm-so101/bin/activate

cd /opt/LeWM-SO101
```

---

## 12. 実験の再現（Reproduction）

第三者による実験の再現を目的として、
各STEPの実行コマンド、入力データ、出力ファイルおよび
期待される実験結果を順次掲載します。

### 12.1 STEP20v2 — LeWM Cube Inference

準備中（Coming Soon）

### 12.2 STEP20v2 Full — Full Trajectory Replay

準備中（Coming Soon）

### 12.3 STEP21 — SO-101 Retargeting

準備中（Coming Soon）

### 12.4 STEP21 Full — Full Trajectory Simulation

準備中（Coming Soon）

### 12.5 STEP22 — Cube Grasp and Lift

準備中（Coming Soon）

### 12.6 STEP23 — Relative Joint Angles

準備中（Coming Soon）

### 12.7 STEP24 — Gripper Mapping

準備中（Coming Soon）

---

## 13. 現在の制約と今後の課題（Limitations and Future Work）

### 13.1 現在の制約

- Expert初期軌道および目標画像への依存
- グリッパー閉鎖動作の個別設計
- Cube初期位置および姿勢の制約
- XZ平面への軌道投影
- ロボット機構の違いによる軌道縮尺の制約
- 単一実験条件における評価
- 実機における把持動作の再現性が未検証

### 13.2 今後の課題

- 実機とシミュレーションの関節角度の対応付け
- グリッパー開口幅の実機キャリブレーション
- 複数関節の同時動作から逐次動作への変換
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

See [LICENSE](LICENSE) for details.

---

Copyright © 2026 Takeo Shibata
