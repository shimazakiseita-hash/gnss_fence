# gnss_fence

![test](https://github.com/shimazakiseita-hash/gnss_fence/actions/workflows/test.yml/badge.svg)

GNSSの測位結果が決められた区域（フェンス）の内側にあるかを、測位の誤差も考えて判定するROS 2のパッケージ

## 概要

`fence_monitor`は、GNSSの測位結果（緯度・経度と共分散）を受け取り、多角形のフェンスに対する状態と、境界までの距離を配信するノード。屋外を走るロボットやドローンが、決められた区域から出ていないかを確かめるのに使える。

GNSSの測位には誤差があるので、境界の近くでは、測位点が内側にあっても実際には外側にいることがある。そこで、境界までの距離が誤差に比べて十分に大きいときだけ内側・外側と判定し、言い切れないときは`uncertain`、測位結果が使えないときは`unknown`とする。

![フェンスの内側の点がinside、境界の近くの点がuncertain、外側の点がoutsideになることを示す図](docs/states.svg)

太線がフェンス、点が測位点、dが境界までの距離、σが測位の標準偏差、kがパラメータ`k_sigma`を表す。破線の円（半径kσ）がフェンスの境界にかかる点、つまり黄色の帯の中にある点が`uncertain`になる。誤差が大きいほど、帯は広くなる。

## インストール

ROS 2のワークスペース（ここでは`~/ros2_ws`）の`src`にクローンし、ビルドする。

```
$ mkdir -p ~/ros2_ws/src
$ cd ~/ros2_ws/src
$ git clone https://github.com/shimazakiseita-hash/gnss_fence.git
$ cd ~/ros2_ws
$ source /opt/ros/jazzy/setup.bash
$ colcon build --packages-select gnss_fence
$ source install/setup.bash
```

## 使い方

### 起動

launchファイルで起動すると、`config/sample.yaml`の設定（約100 m四方のフェンス）が使われる。

```
$ ros2 launch gnss_fence gnss_fence.launch.py
```

別のフェンスを使うときは、`config/sample.yaml`をコピーして書き換え、引数`config`で渡す。

```
$ ros2 launch gnss_fence gnss_fence.launch.py config:=$HOME/my_fence.yaml
```

launchファイルを使わず、パラメータを直接渡して起動することもできる。

```
$ ros2 run gnss_fence fence_monitor --ros-args -p "polygon:=[35.0,140.0,35.0,140.0011,35.0009,140.0011,35.0009,140.0]"
```

### 実行例

launchファイルで起動したまま、別の端末でフェンスの中央の測位結果を送る例。水平方向の分散は1 m²としている。

```
$ ros2 topic pub -r 5 /fix sensor_msgs/msg/NavSatFix "{status: {status: 0}, latitude: 35.00045, longitude: 140.00055, position_covariance: [1,0,0,0,1,0,0,0,1], position_covariance_type: 2}"
```

さらに別の端末で受信すると、次のように表示される。

```
$ ros2 topic echo --once /fence/state
data: inside
---
$ ros2 topic echo --once /fence/margin
data: 49.923262235518855
---
```

境界まで約50 mあり、誤差に比べて十分に遠いので`inside`になる。

次に、同じ位置のまま、水平方向の分散を900 m²（標準偏差30 m）にして送る。

```
$ ros2 topic pub -r 5 /fix sensor_msgs/msg/NavSatFix "{status: {status: 0}, latitude: 35.00045, longitude: 140.00055, position_covariance: [900,0,0,0,900,0,0,0,1], position_covariance_type: 2}"
```

```
$ ros2 topic echo --once /fence/state
data: uncertain
---
$ ros2 topic echo --once /fence/margin
data: 49.923262235518855
---
```

測位点も境界までの距離も同じだが、誤差が大きく内側とは言い切れないので`uncertain`に変わる。`uncertain`を受け取ったら、減速する、フェンスの内側へ戻る、測位の精度が回復するまで待つ、といった安全側の行動をとるとよい。

送るのを止めると、約2秒後に`unknown`になる。

`status`を省略すると「未設定」を表す-2になり、`unknown`と判定される。手で送るときは`status: {status: 0}`を付ける。

## ノード: fence_monitor

### 購読するトピック

| トピック | 型 | 内容 |
| --- | --- | --- |
| `fix` | `sensor_msgs/msg/NavSatFix` | GNSSの測位結果。QoSはセンサデータ用（`qos_profile_sensor_data`） |

### 配信するトピック

| トピック | 型 | 内容 |
| --- | --- | --- |
| `fence/state` | `std_msgs/msg/String` | `inside`、`outside`、`uncertain`、`unknown`のいずれか |
| `fence/margin` | `std_msgs/msg/Float64` | 境界までの距離 [m]。内側が正、外側が負。`unknown`のときは`nan` |

`fix`を1件受け取るたびに、両方を1件ずつ配信する。`fix`が途絶えている間は、`unknown`と`nan`を0.5秒ごとに配信する。

### パラメータ

| パラメータ | 型 | デフォルト | 内容 |
| --- | --- | --- | --- |
| `polygon` | 小数の配列 | なし（必須） | フェンスの頂点。`[緯度1, 経度1, 緯度2, 経度2, ...]`の順 [度] |
| `k_sigma` | 小数 | 2.0 | 内側・外側と判定するのに必要な距離が、標準偏差の何倍か |
| `timeout` | 小数 | 2.0 | `fix`が途絶えたとみなすまでの時間 [s] |

- `polygon`の頂点は、境界に沿って順番に並べる。右回りでも左回りでもよい。最初の頂点を最後に繰り返す必要はない
- 凹んだ多角形や、経度180度をまたぐ多角形も使える
- 値は小数で書く。`3`のような整数はエラーになるので、`3.0`と書く
- パラメータは起動時に読み込む。起動中に変更しても反映されない

### 終了ステータス

設定に誤りがあると、理由を標準エラー出力に表示し、終了ステータス1で終了する。

```
$ ros2 run gnss_fence fence_monitor
fence_monitor: polygon is required.
[ros2run]: Process exited with failure 1
```

次の場合にエラーになる。

- `polygon`がない、要素数が奇数、頂点が3つ未満、緯度・経度が範囲外
- `polygon`の連続する頂点が同じ、辺どうしが交差または接触している、面積が0
- `k_sigma`または`timeout`が0以下
- パラメータの型が違う、または値が`nan`や無限大

## 判定方法

境界までの距離（`fence/margin`）をd、水平方向の標準偏差をσとして、次のように判定する。

| 条件 | 状態 |
| --- | --- |
| d > `k_sigma` × σ | `inside` |
| d < -`k_sigma` × σ | `outside` |
| 上のどちらでもない | `uncertain` |

`k_sigma`がデフォルトの2.0なら、実際には外側にいるのに`inside`と誤って判定する確率は、測位1回あたり約2.3%以下になる（誤差が正規分布に従い、近くの境界が直線とみなせる場合）。内側にいるのに`outside`と判定する確率も同じ。`k_sigma`を大きくするほど、慎重な判定になる。

次の場合は、距離を計算せずに`unknown`とする。

- 測位できていない（`status`が0未満）
- 共分散の種類が不明（`position_covariance_type`が0）
- 緯度・経度が範囲外、`nan`、無限大のいずれか
- 水平方向の分散が0以下、または水平方向の共分散に`nan`か無限大がある
- `fix`が`timeout`秒以上届いていない（起動直後も同じ）

σは、`position_covariance`のうち東西・南北の2×2の行列の最大固有値の平方根とする。これは誤差が最も大きい方向の標準偏差にあたる。上下方向の値は使わない。

距離は、緯度・経度の差を度のまま扱わず、測位点を原点とする平面上の座標 [m] に直して計算する。変換にはWGS84楕円体の子午線曲率半径と卯酉線曲率半径を使う。

## 制限

- 地球の表面を平面とみなして計算するので、フェンスが広いほど距離の誤差が大きくなる（下の表）。また、極の近くでの使用には向かない
- 途絶えたかどうかは0.5秒ごとに調べるので、`unknown`になるまでの時間は`timeout`より最大で約0.5秒長くなる
- 測位した時刻（`header.stamp`）は確認しない。遅れて届いた古い測位結果も、新しいものとして扱う
- 状態と距離を配信するだけで、ロボットを止める機能はない

次の表は、WGS84楕円体上の3次元座標から求めた距離と比べたときの最大誤差。フェンスは南西の頂点を表の緯度に置いた正方形で、辺は緯線・経線に沿うものとした。フェンスの内側と、外側に一辺の半分の距離までの範囲を、縦横21点ずつの格子で調べた。

| フェンスの一辺 | 北緯35度 | 北緯60度 |
| --- | --- | --- |
| 100 m | 0.001 m未満 | 0.001 m未満 |
| 1 km | 約0.01 m | 約0.02 m |
| 10 km | 約1.0 m | 約2.4 m |
| 100 km | 約98 m | 約240 m |

辺を頂点どうしを結ぶ最短の線と考えると、誤差はこの約1.4倍になる。どちらの場合も、一辺1 km程度までなら0.04 m以下で、GNSSの測位誤差に比べて十分に小さい。

## テスト

```
$ bash ~/ros2_ws/src/gnss_fence/test/test.bash ~
```

引数には`ros2_ws`があるディレクトリを指定する。すべて成功すると、最後に`OK`と表示する。

## 必要なソフトウェア

- ROS 2
  - テスト済みバージョン: Jazzy Jalisco
- Python
  - テスト済みバージョン: 3.12

## テスト環境

- Ubuntu 24.04 LTS（WSL2）
- GitHub Actionsの`ros:jazzy`コンテナ

## ライセンスと著作権

- このソフトウェアパッケージは、3条項BSDライセンスの下、再頒布および使用が許可されます。
- © 2026 Seita Shimazaki
