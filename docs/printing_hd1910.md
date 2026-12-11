# HD-1910 版の印刷ガイド（Bambu Lab H2D 向け）

元の [printing.md](printing.md) を HD-1910 版に合わせたものです。修正版の部品は `cad/hd1910/stl/`、それ以外は `cad/stl/` の STL を使います。

## 印刷する部品

| 部品 | 数 | ファイル | 備考 |
|---|:-:|---|---|
| foot | 2 | cad/stl/foot.stl | |
| tibia_left / tibia_right | 1 / 1 | cad/stl/ | |
| femur_left / femur_right | 1 / 1 | cad/stl/ | |
| hip | 2 | cad/stl/hip.stl | 軸受け部品（向きに注意） |
| ankle_dbl_block | 2 | cad/stl/ | |
| hip_dbl_block_left / right | 1 / 1 | cad/stl/ | |
| **spacer（HD-1910 版）** | 4 | cad/hd1910/stl/spacer.stl | |
| pelvis | 1 | cad/stl/pelvis.stl | 軸受け部品（向きに注意） |
| **chest（HD-1910 版）** | 1 | cad/hd1910/stl/chest.stl | |
| **trunk_top（HD-1910 版）** | 1 | cad/hd1910/stl/trunk_top.stl | 首サーボの出力軸とプラグ用の逃げあり |
| **head（HD-1910 版）** | 1 | cad/hd1910/stl/head.stl | |
| arm_bearing_support | 2 | cad/stl/ | 軸受け部品（向きに注意） |
| **shoulder（HD-1910 版）** | 2 | cad/hd1910/stl/shoulder.stl | 軸受け部品（向きに注意） |
| humerus | 2 | cad/stl/ | |
| **radius（HD-1910 版）** | 2 | cad/hd1910/stl/radius.stl | 背面側は HD-1910 の背面ホーンに乗るだけ（ネジなし） |
| idle_horn | 4 | cad/stl/ | 足首・股ロールの反対側の軸受け |
| idle_cap | **4**（元は 6） | cad/stl/ | 肘用の 2 個は不要 |
| board_spacer | 4 | cad/stl/ | |

## プレート（`cad/hd1910/print/`）

| ファイル | 内容 | 最大高さ |
|---|---|---|
| plate1_legs.3mf | 脚：foot×2、tibia×2、femur×2、ankle_dbl_block×2、hip_dbl_block×2、hip×2、spacer×4 | 62 mm |
| plate2_torso.3mf | 胴体：pelvis、chest、trunk_top | 108 mm |
| plate3_arms_head.3mf | 腕・頭・小物：head、shoulder×2、humerus×2、radius×2、arm_bearing_support×2、idle_horn×4、idle_cap×4、board_spacer×4 | 40 mm |

向きは、元のガイドの [Part Orientation](printing.md#part-orientation) の画像に合わせています。
hip、pelvis、arm_bearing_support、shoulder は軸受け面が上、radius は肘の軸が垂直（ホーン側の耳が上）、idle_horn と idle_cap は画像と同じ向きです。
hip_dbl_block と ankle_dbl_block は横に寝かせています。tibia と femur は耳を水平に寝かせています。上側の耳の下に高さ 35 mm ほどのサポートが立つので、サポートは Tree Strong にしてください。立てて刷ると、ケーブル用の爪と軸受けの耳が積層の境目で折れやすいためです。
そのほかの部品は、接地面が大きくオーバーハングが少ない面を自動で選んでいます（trunk_top だけは上面を下にしています）。

Bambu Studio で開くと「無効な設定のため、ジオメトリのみ読み込みます」と表示されます。形状だけの 3MF なので正常です。
プリンタ・フィラメント・プロセスを選んでからスライスしてください。

## 推奨設定（Bambu Studio）

- プリンタ：H2D、0.4 mm ノズル
- 材料：PLA（元の推奨どおり）。Bambu PLA Basic / Matte で十分です。
- 積層：0.12 mm（「0.12mm Fine」プロファイル）。時間を短くしたい脚・胴体は 0.16 mm でも可。
- 壁：3 周。HD-1910 はトルクが大きいので、脚の部品（tibia、femur、hip、*_dbl_block）と radius・shoulder は 4 周を推奨。
- インフィル：15%（元の推奨）。上の負荷部品は 25% のジャイロイドを推奨。
- サポート：ツリー（自動）、スタイルは「Tree Strong」か「Tree Hybrid」、しきい角 30°。サポート材（Support for PLA/ABS）は接触面だけに使い、サポート本体は部品と同じ材料にする。
  H2D の 2 ノズルを使う場合、サポート接触面に Bambu Support for PLA を使うと、軸受け面がきれいに仕上がります。
- ブリム：pelvis（立てて印刷）と hip には付ける。
- プレートを開いたら「Arrange」（A キー）で並べ直してもかまいません。

## 作り直し

```bash
python cad/hd1910/tools/make_print_plates.py cad/hd1910/print
```
