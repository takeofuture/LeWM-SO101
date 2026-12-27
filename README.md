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
> 現在、シミュレーション実験まで完了しています。
> 再現環境の整備および実機への移植を進めています。

---

## 1. プロジェクト概要

本プロジェクトは、東京大学 松尾・岩澤研究室が提供する
「Physical AI 2026 応用編2 エンジニアリング」の
最終課題として取り組んでいる研究開発プロジェクトです。

- [Physical AI 2026 応用編2 エンジニアリング](https://weblab.t.u-tokyo.ac.jp/lecture/course-list/physical-ai/advanced2/)

学習済み世界モデル（World Model）である LeWorldModel（LeWM）を利用し、
画像から計画されたロボットの動作を、異なる機構を持つ低価格ロボットアーム
SO-101へ転移することを目的としています。

世界モデルによる動作計画、逆運動学（IK）、物理シミュレーション、
実機への動作変換を組み合わせ、Sim-to-Realの実現を目指します。

---

## 2. 研究背景

世界モデルは、環境との相互作用によって生じる未来の状態を予測し、
目標達成に向けた行動計画に利用できるモデルです。

一方、世界モデルが学習した環境と実際に利用するロボットでは、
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

---

## 3. 研究目的

本研究では、以下の課題に取り組みます。

1. 学習済み世界モデルによる物体把持・持ち上げ動作の計画
2. 異なるロボット機構間での手先軌道の変換
3. 逆運動学によるSO-101の関節角度の算出
4. MuJoCoによる物理的な把持動作の検証
5. シミュレーション結果から実機用動作指令への変換
6. 実機とシミュレーションの比較評価

最終的には、高性能なロボット環境で学習された世界モデルを、
低価格なロボットアームへ応用する可能性を検証します。

---

## 4. システム構成

```mermaid
flowchart TD
    A[Pretrained LeWorldModel]
    B[Image Goal]
    C[Model Predictive Control]
    D[UR5e Cube Manipulation]
    E[End-Effector Trajectory]
    F[Coordinate Transformation]
    G[Inverse Kinematics]
    H[SO-101 MuJoCo Simulation]
    I[Cube Grasp and Lift]
    J[Joint Angle Extraction]
    K[Gripper Calibration]
    L[motor_steps.json]
    M[Physical SO-101]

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
    J --> L
    K --> L
    L --> M
```

---

## 5. 使用技術

| 項目 | 使用技術 |
|---|---|
| 世界モデル | LeWorldModel (LeWM) |
| モデルアーキテクチャ | JEPA |
| 行動計画 | Model Predictive Control (MPC) |
| 最適化 | Cross-Entropy Method (CEM) |
| 軌道変換 | Inverse Kinematics (IK) |
| 物理シミュレーション | MuJoCo |
| 元ロボット | UR5e + Robotiq Gripper |
| 転移先ロボット | SO-101 |
| 実機制御（予定） | Hugging Face LeRobot |
| 開発言語 | Python |
| 計算環境 | AWS EC2 / NVIDIA GPU |

---

## 6. 実験工程

| STEP | 内容 | 状態 |
|---|---|---|
| 00 | 実験環境構築・再現環境整理 | 🔄 |
| 10 | LeWM Cubeモデル取得 | ✅ |
| 11 | Expertデータセット準備 | ✅ |
| 20v2 | LeWM推論・正面方向への姿勢補正 | ✅ |
| 21 | SO-101への軌道変換・IK | ✅ |
| 21 Full | 全フレームの軌道再現 | ✅ |
| 22 | Cube把持・持ち上げシミュレーション | ✅ |
| 23 | 相対関節角度抽出・軌道圧縮 | ✅ |
| 24 | グリッパー角度・開口幅変換 | ✅ |
| 25 | 実機グリッパーキャリブレーション | ⏳ |
| 26 | motor_steps.json生成・逐次動作SIM | ⏳ |
| 27 | Sim-to-Real実験・比較評価 | ⏳ |

---

## 7. 実験方法

### STEP20v2 — World Model Planning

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

初期動作には姿勢補正を加えたExpert軌道を使用し、
Frame 24以降はExpert画像を中間目標としたLeWMによる
XZ方向のMPC計画を行います。

グリッパーの閉鎖指令は固定しています。

### STEP21 — Cross-Embodiment Transfer

LeWMによって計画された手先軌道を抽出し、
SO-101の作業空間に合わせて変換します。

- 相対座標への変換
- XZ平面への投影
- 軌道の縮尺調整
- 逆運動学による関節角度算出
- 全50フレームの動作再現

### STEP22 — Physics-Based Grasping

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

1. INITIAL
2. OPEN
3. APPROACH
4. DESCEND
5. CLOSE
6. GRIP
7. LIFT
8. HOLD

接近・持ち上げ軌道にはSTEP21の変換結果を利用し、
グリッパーの開閉および保持動作は個別に設計しています。

### STEP23 — Joint Angle Extraction

物理シミュレーションから各関節の角度を抽出し、
実機への転移に向けて相対角度への変換と軌道圧縮を行います。

| Motor ID | Joint |
|---|---|
| ID1 | Shoulder Pan |
| ID2 | Shoulder Lift |
| ID3 | Elbow Flex |
| ID4 | Wrist Flex |
| ID5 | Wrist Roll |
| ID6 | Gripper |

### STEP24 — Gripper Mapping

MuJoCo上のグリッパー関節角度と、
グリッパーの開口幅との対応関係を算出します。

実機側のグリッパーポイントとシミュレーション角度を
開口幅（mm）という共通の物理量を介して変換するための準備です。

---

## 8. 実験結果

### 8.1 LeWMによるCube持ち上げ

| 評価項目 | 結果 |
|---|---:|
| Expert最終持ち上げ高さ | 245.03 mm |
| LeWM MPC最終持ち上げ高さ | 233.11 mm |
| LeWM MPC最大持ち上げ高さ | 234.45 mm |
| Cube最終位置誤差 | 15.63 mm |
| 手先最終位置誤差 | 16.72 mm |

### 8.2 SO-101への軌道変換

| 評価項目 | 結果 |
|---|---:|
| 軌道縮尺 | 0.20 |
| 元フレーム数 | 50 |
| 最大IK位置誤差 | 0.196 mm |
| 最大姿勢偏差 | 4.424° |
| 軌道追従RMSE | 0.138 mm |
| 最大軌道追従誤差 | 0.275 mm |

### 8.3 SO-101による物理把持シミュレーション

| 評価項目 | 結果 |
|---|---:|
| Cube把持 | Success |
| 最大持ち上げ高さ | 40.95 mm |
| 最終持ち上げ高さ | 39.98 mm |
| 保持中の両指接触率 | 100% |
| 保持中の支持面接触率 | 0% |
| 動作時間 | 12.8 sec |

### 8.4 軌道圧縮

| 評価項目 | 結果 |
|---|---:|
| 元サンプル数 | 2,561 |
| 圧縮後キーフレーム数 | 50 |
| データ点削減率 | 98.05% |
| 許容誤差 | 0.25° |
| 最大復元誤差 | 0.223° |

### 8.5 グリッパー開口幅

| Phase | SIM Angle | Tip Gap |
|---|---:|---:|
| INITIAL | 41.692° | 70.622 mm |
| OPEN | 65.905° | 99.304 mm |
| DESCEND | 65.890° | 99.287 mm |
| CLOSE | 29.839° | 55.341 mm |
| GRIP | 29.372° | 54.726 mm |
| LIFT | 27.137° | 51.770 mm |
| HOLD | 27.057° | 51.662 mm |

> 上記は特定の実験条件におけるシミュレーション結果です。
> 複数条件での成功率および実機での再現性は今後評価します。

---

## 9. デモ動画

実験動画および比較画像を順次掲載予定です。

| STEP | Video |
|---|---|
| 20v2 | LeWM Cube Manipulation |
| 21 | UR5e vs SO-101 |
| 22 | SO-101 Cube Grasp and Lift |
| 23 | Joint Angle Visualization |
| 24 | Gripper Mapping |
| 27 | Simulation vs Real Robot |

---

## 10. 実行環境

| 項目 | 環境 |
|---|---|
| Cloud | AWS EC2 |
| Instance | g4dn.xlarge |
| GPU | NVIDIA T4 16GB |
| OS | Ubuntu 24.04 |
| Python | 3.10.19 |
| Package Manager | uv |
| Physics Engine | MuJoCo |
| Rendering | EGL |

### ディレクトリ構成（予定）

```text
LeWM-SO101/
├── README.md
├── LICENSE
├── requirements.txt
├── setup.sh
├── reproduce.py
├── scripts/
├── external/
│   ├── le-wm/
│   └── mujoco_menagerie/
├── checkpoints/
├── datasets/
├── results/
├── examples/
└── docs/
```

### Installation

現在、第三者が再現可能な実行環境を整備しています。

インストール方法、学習済みモデルの取得方法、
データセットの準備および各実験の実行コマンドを順次掲載します。

---

## 11. 現在の制約と今後の課題

- Expert初期軌道および目標画像への依存
- グリッパー閉鎖動作の個別設計
- XZ平面への軌道投影
- ロボット機構の違いによる軌道縮尺の制約
- 実機とシミュレーションの関節角度の対応付け
- 複数関節の同時動作から逐次動作への変換
- 実機における重力、摩擦、バックラッシュの影響
- 異なるCubeサイズおよび初期位置への汎化性能
- Sim-to-Realにおける動作精度の評価

---

## 12. References

### LeWorldModel

LeWorldModel: Stable End-to-End Joint-Embedding Predictive Architecture from Pixels

- https://github.com/lucas-maes/le-wm

### MuJoCo

- https://github.com/google-deepmind/mujoco

### MuJoCo Menagerie

- https://github.com/google-deepmind/mujoco_menagerie
- https://github.com/google-deepmind/mujoco_menagerie/tree/main/robotstudio_so101

### LeRobot

- https://github.com/huggingface/lerobot

### Course

- [東京大学 松尾・岩澤研究室 Physical AI 2026 応用編2](https://weblab.t.u-tokyo.ac.jp/lecture/course-list/physical-ai/advanced2/)

---

## 13. Acknowledgements

本プロジェクトでは、LeWorldModel、MuJoCo、
MuJoCo Menagerie、Hugging Face LeRobotをはじめとする
オープンソースプロジェクトを活用しています。

各研究者、開発者およびコミュニティに感謝いたします。

本リポジトリは受講者による自主的な最終課題プロジェクトです。

---

## 14. Author

Takeo Shibata

Physical AI 2026 — Advanced Course 2
Final Project

---

## 15. License

The original code and documentation developed for this project
are released under the MIT License.

Third-party software, pretrained models, datasets and robot assets
remain subject to their respective licenses and terms of use.

See [LICENSE](LICENSE) for details.
