# odometry_calculator

ROS 2 Jazzyを使用した、差動二輪ロボットのオドメトリ計算パッケージです。

左右の車輪に取り付けられたエンコーダから取得したカウント数をもとに、ロボットの位置・向き・速度を計算し、`/odom` トピックとして配信します。

## 機能

- 左右のエンコーダカウント数を取得
- 左右の車輪の移動距離を計算
- ロボットの位置（\(x,y\)）と向き（\(\theta\)）を推定
- 並進速度と角速度を計算
- オドメトリ情報を `/odom` トピックに配信
- タイヤ半径、左右タイヤ間隔、エンコーダ分解能をパラメータで変更可能

## 動作環境

- Ubuntu 24.04
- ROS 2 Jazzy
- Python 3

## パッケージ構成

```text
odometry_calculator/
├── .github/
│   └── workflows/
│       └── ros2-ci.yml
├── odometry_calculator/
│   ├── __init__.py
│   └── odometry_node.py
├── resource/
│   └── odometry_calculator
├── test/
│   ├── test_copyright.py
│   ├── test_flake8.py
│   └── test_pep257.py
├── .gitignore
├── LICENSE
├── README.md
├── package.xml
├── setup.cfg
└── setup.py
```

## 使用方法

### 1. パッケージの取得

```bash
cd ~/ros2_ws/src
git clone https://github.com/MasaharuWatanabe1/odometry_calculator.git
```

### 2. ビルド

```bash
cd ~/ros2_ws
colcon build --packages-select odometry_calculator
```

### 3. 環境設定

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
```

### 4. ノードの起動

```bash
ros2 run odometry_calculator odometry_node
```

## トピック

### 入力トピック

| トピック名 | メッセージ型 | 内容 |
|---|---|---|
| `/left_encoder` | `std_msgs/msg/Int64` | 左車輪の累積エンコーダカウント数 |
| `/right_encoder` | `std_msgs/msg/Int64` | 右車輪の累積エンコーダカウント数 |

入力する値は、前回の値からの増分ではなく、エンコーダの累積カウント数です。

### 出力トピック

| トピック名 | メッセージ型 | 内容 |
|---|---|---|
| `/odom` | `nav_msgs/msg/Odometry` | ロボットの位置・向き・速度 |

`/odom` には、位置と姿勢を `pose`、並進速度と角速度を `twist` として格納します。

## パラメータ

| パラメータ名 | 初期値 | 単位 | 内容 |
|---|---:|---|---|
| `wheel_radius` | 0.05 | m | タイヤ半径 |
| `wheel_separation` | 0.30 | m | 左右タイヤの間隔 |
| `ticks_per_revolution` | 360 | count/rev | タイヤ1回転あたりのエンコーダカウント数 |

パラメータはノードの起動時に変更できます。

例：

```bash
ros2 run odometry_calculator odometry_node --ros-args -p wheel_radius:=0.10
```

## オドメトリの計算方法

エンコーダのカウント数から左右の車輪の移動距離を求め、それらを利用してロボットの位置と向きを計算します。

### 1. 1カウントあたりの移動距離

タイヤの円周を1回転あたりのエンコーダカウント数で割ることで、1カウントあたりの移動距離を求めます。

$$
d=\frac{2\pi r}{N}
$$

### 2. 左右の車輪の移動距離

左右それぞれのエンコーダカウントの変化量から、車輪の移動距離を計算します。

$$
d_L=\Delta n_L\cdot d
$$

$$
d_R=\Delta n_R\cdot d
$$

### 3. ロボットの並進移動量と回転量

左右の車輪の移動距離の平均から並進移動量を求め、左右の移動距離の差から回転角度を求めます。

$$
\Delta s=\frac{d_R+d_L}{2}
$$

$$
\Delta\theta=\frac{d_R-d_L}{L}
$$

### 4. 位置と向きの更新

ロボットの移動中の向きの変化を考慮するため、中点近似を用いて位置と向きを更新します。

$$
x_{\mathrm{new}}=x+\Delta s\cos\left(\theta+\frac{\Delta\theta}{2}\right)
$$

$$
y_{\mathrm{new}}=y+\Delta s\sin\left(\theta+\frac{\Delta\theta}{2}\right)
$$

$$
\theta_{\mathrm{new}}=\theta+\Delta\theta
$$

### 5. 速度の計算

移動量と回転角度を経過時間で割ることで、並進速度と角速度を求めます。

$$
v=\frac{\Delta s}{\Delta t}
$$

$$
\omega=\frac{\Delta\theta}{\Delta t}
$$

### 記号の説明

| 記号 | 意味 |
|---|---|
| $r$ | タイヤ半径 [m] |
| $N$ | タイヤ1回転あたりのエンコーダカウント数 |
| $L$ | 左右タイヤ間隔 [m] |
| $\Delta n_L$ | 左車輪のエンコーダカウント変化量 |
| $\Delta n_R$ | 右車輪のエンコーダカウント変化量 |
| $d$ | 1カウントあたりの移動距離 [m] |
| $d_L$ | 左車輪の移動距離 [m] |
| $d_R$ | 右車輪の移動距離 [m] |
| $\Delta s$ | ロボットの並進移動量 [m] |
| $\Delta \theta$ | ロボットの回転角度 [rad] |
| $\Delta t$ | 経過時間 [s] |
| $(x,y)$ | ロボットの位置 [m] |
| $\theta$ | ロボットの向き [rad] |
| $v$ | 並進速度 [m/s] |
| $\omega$ | 角速度 [rad/s] |

## 動作確認

以下の条件で動作確認を行いました。

- 左右のエンコーダカウント数を同じ量だけ増加させた場合、ロボットが直進すること
- 左右のエンコーダカウント数に差をつけた場合、ロボットが旋回すること
- タイヤ半径を変更すると、計算される移動距離が変化すること
- 左右タイヤ間隔を変更すると、計算される回転角度が変化すること
- エンコーダ分解能を変更すると、計算される移動距離が変化すること
- 並進速度と角速度が `/odom` に出力されること

各パラメータを変更した際にも、設定値に応じて計算結果が変化することを確認しました。

## テストの実行について

GitHub Actionsでは、ROS 2 Jazzyの環境構築、パッケージのビルドおよびテストを実行します。そのため、テストの完了までに数分程度かかる場合があります。

## 生成AIの利用について

本パッケージの開発では、生成AIとしてChatGPTを利用しました。主に、プログラムの修正やエラーの解決、READMEの文章の推敲に使用しました。

## ライセンス

このパッケージは BSD 3-Clause License のもとで公開しています。

Copyright (c) 2026 Masaharu Watanabe
