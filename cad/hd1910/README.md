# HD-1910 版の印刷部品

Feetech HD-1910-C001 を使うために修正した部品です。ここにない部品は `cad/step`・`cad/stl` の元のファイルをそのまま使います。

HD-1910 は、出力ホーン面・PCD12 の 4 穴・背面の M2 取付穴（±8, 7.5）が XL330 と同じ位置にあります。
一方、背面にアイドラーホーン（Ø17.4、厚さ 3 mm、中央ネジ頭まで 3.4 mm）が出ているので、
XL330 の背面が平らだった箇所（`XL330_without_horn`）に当たる部品を加工しています。
関節の位置は変わらないため、URDF／MJCF の運動学は元のままです。

| 部品 | 数 | 変更内容 |
|---|---|---|
| spacer | 4 | 中央を背面ホーンが回るため、ピン付きの小ブロック 2 個に分割（1 ファイルに 2 個入り） |
| chest | 1 | 股ヨー 2 個の背面ホーン用に Ø18.6 の逃げ（深さ 3.5 mm、ネジ頭部 Ø6.4） |
| trunk_top | 1 | 首サーボの背面ホーン用に Ø18.6 の穴（板厚が薄いため貫通） |
| head | 1 | 首サーボ出力ホーンの中央ネジ頭用に Ø6.2 × 1.4 mm の逃げ |
| shoulder | 2 | 肩ピッチ出力ホーンの中央ネジ頭用に Ø6.2 × 1.4 mm の逃げ |
| radius | 2 | 肘の背面側を DC15 アイドルキャップから HD-1910 の背面ホーンへの固定に変更。ホーン面に座る 4 mm 厚の板（外側へ 2 mm 追加）に M2 用の穴 4 個（PCD12、座ぐり Ø4.2 × 1 mm）と中央 Ø6.2 穴 |

部品の増減:

- 肘の DC15 アイドルキャップ（2 個）と、それを留めるネジは不要です。
- radius を背面ホーンに留めるため、M2 × 5 mm のネジが 8 本（4 本 × 2）必要です。
- 足首・股ロールの DC15 アイドルホーン（パッシブ軸受け）はそのまま使います。

## 作り直し方・確認方法

```bash
# OCP（cadquery-ocp）が入った Python で実行
python cad/hd1910/tools/make_hd1910_parts.py <HD-1910-C001.stp>        # step/ と stl/ を生成
python cad/hd1910/tools/check_interference.py <HD-1910-C001.stp>       # 全 19 軸に HD-1910 を置いて干渉を確認
```

HD-1910 の STEP は [JoyandAI/OpenMicroDuck](https://github.com/JoyandAI/OpenMicroDuck) の `cad/HD-1910-C001-20260902.stp` を使っています（CC BY-NC-SA のため同梱していません）。
## 組立全体（`microban_hd1910.step`）

サーボ 19 個を HD-1910 に、上の 6 部品を修正版に入れ替え、肘の DC15 アイドルキャップとそのネジを外した組立です。
Onshape の「Create → Import」でこのファイルを取り込むと、組立（Assembly）と部品（Part Studio）が作られます。
作り直す場合は `python cad/hd1910/tools/build_assembly.py cad/microban.step <HD-1910-C001.stp> cad/hd1910/step cad/hd1910/microban_hd1910.step` を実行します。

`preview/` に、元の部品と修正後の部品を並べた画像があります。Onshape で確認する場合は、`step/` のファイルを新しいドキュメントに Import してください。
