# mtk_preloader_modes.py

MediaTek Preloader の USB 接続を検出し、対応する起動モード要求を送信するツールです。
- mediatekのusbドライバは検索して自力で最初にインストールしをお願いします🙇💦

## 対応モード

| `--mode` | 内容 |
|---|---|
| `fastboot` | Fastboot |
| `meta` | META |
| `advmeta` | Advanced META |
| `factory` | Factory |
| `ate` | ATE Factory / Signalling Test |
| `at-nboot` | 通常起動要求 |

## 必要なもの

- Python **3.9 以降を推奨**
- MediaTek Preloader USB（VID `0E8D` / PID `2000`）
- USB データ通信に対応したケーブル
- `pyserial` と `pyusb`

## 使い方

スクリプトと同じフォルダーで実行します。

```bash
# モード一覧
python3 mtk_preloader_modes.py --list-modes

# 接続せずに要求内容だけ確認
python3 mtk_preloader_modes.py --mode meta --dry-run

# メニューから選択して実行（既定：auto 接続）
python3 mtk_preloader_modes.py

# モードを指定して実行
python3 mtk_preloader_modes.py --mode fastboot

# USB Bulk / シリアルを明示
python3 mtk_preloader_modes.py --transport usb --mode meta
python3 mtk_preloader_modes.py --transport serial --mode fastboot

# 検出待ちを30秒に制限
python3 mtk_preloader_modes.py --mode fastboot --detect-timeout 30
```

## 実行手順

1. 対象端末の電源を切ります。
2. ツールを起動してモードを選択します。
3. 端末を USB 接続し、Preloader が検出されるまで待ちます。
4. `READY` 受信後に要求が送信され、応答が表示されます。
5. Fastboot / META などへの切り替え後は、PC 側で USB の再認識を確認します。
