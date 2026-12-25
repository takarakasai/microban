# padview

SSH越しのターミナルで、ゲームパッドの入力をリアルタイムに確認するツールです。
Linux の evdev (`/dev/input/event*`) を読むので、`js0` (JOYDEV) がないカーネルでも動きます。

```
 接続中  Wireless Controller
 /dev/input/event0  Bluetooth 054c:0ce6  DualSense (hid-generic)   120 更新/秒
┌ Left ─────────────────┐┌ Right ────────────────┐┌ 履歴 (秒) ─────────────────┐
│           |           ││           |           ││  10.32 Cross    0x131  down│
│           |          O││           |           ││   7.82 Left     HATX-  up  │
│-----------+-----------││-----------+-----------││   7.75 Left     HATX-  down│
│           |           ││           O           ││                            │
└ +1.00 -0.50 (255,64) ─┘└ +0.00 +1.00 (128,255) ┘└────────────────────────────┘
```

## 使い方

```bash
./padview            # 画面表示。q で終了、r で履歴と確認済みの印を消す
./padview --list     # 見つかったゲームパッドの一覧
./padview --raw      # 1行ずつ出力 (ログ保存用)。Ctrl-C で終了
./padview -d /dev/input/event5   # デバイスを指定
```

パッドが切れると待機画面になり、つながると自動で再開します。
「権限がありません」と出たら `sudo usermod -aG input $USER` を実行し、SSH に入り直してください。

## ビルド

使う機械の上で:

```bash
cargo build --release     # target/release/padview
```

PC から 64bit ARM (Radxa, Raspberry Pi) 用に作る場合。静的リンクなので OS の版を問いません:

```bash
rustup target add aarch64-unknown-linux-musl
CARGO_TARGET_AARCH64_UNKNOWN_LINUX_MUSL_LINKER=rust-lld \
  cargo build --release --target aarch64-unknown-linux-musl
```

## DualSense のコード

同じ DualSense でも、カーネルのドライバによってコードが変わります。padview は自動で見分けます。
`hid-generic` では `BTN_SOUTH` などの名前と実際のボタンの位置が一致しません。

| 操作 | hid-generic | hid-playstation |
|---|---|---|
| Cross / Circle | 0x131 / 0x132 | 0x130 / 0x131 |
| Square / Triangle | 0x130 / 0x133 | 0x134 / 0x133 |
| L1 / R1 | 0x134 / 0x135 | 0x136 / 0x137 |
| L2 / R2 (ボタン) | 0x136 / 0x137 | 0x138 / 0x139 |
| L3 / R3 | 0x13a / 0x13b | 0x13d / 0x13e |
| Create / Options | 0x138 / 0x139 | 0x13a / 0x13b |
| PS | 0x13c | 0x13c |
| タッチパッド押し込み | 0x13d | 別デバイス |
| 左スティック | ABS_X / ABS_Y | ABS_X / ABS_Y |
| 右スティック | ABS_Z / ABS_RZ | ABS_RX / ABS_RY |
| L2 / R2 (アナログ) | ABS_RX / ABS_RY | ABS_Z / ABS_RZ |
| 十字キー | ABS_HAT0X / ABS_HAT0Y | ABS_HAT0X / ABS_HAT0Y |

DualSense 以外のパッドは、名前を推測せず生のコードと軸の値を表示します。
