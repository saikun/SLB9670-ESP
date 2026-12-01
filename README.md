# 引き継ぎ資料：SLB9670（TPM 2.0）× ESP32 ハードウェア乱数取得プロジェクト

## 1. プロジェクトの目的と全体方針
* **目的**: Infineon製TPM 2.0チップ（`SLB9670`）からハードウェア乱数を取り出し、ESP32経由でPCへ送信する。
* **アーキテクチャ方針（スマートブリッジ構成）**:
  * ESP32を単なる透過型UART-SPI変換器にすると、TPM特有のSPI Wait State（待機サイクル）処理とPC側シリアル遅延が噛み合わず煩雑になる。
  * そのため、**SPIの低レイヤー制御（TCG PTP/TISプロトコル）およびTPMコマンド処理はESP32側で完結**させ、UART経由でPCと乱数データをやり取りする構成とする。
* **実装方針（案）**:
  * 外部ライブラリを使わず、TISレジスタ制御＋`TPM2_Startup`・`TPM2_GetRandom`の2コマンドのみを直接実装するミニマル構成を第一候補としている（将来的な拡張を重視する場合は `wolfTPM` も選択肢）。

---

## 2. ハードウェア仕様
### TPMモジュール
* **搭載チップ**: Infineon OPTIGA™ TPM `SLB9670 VQ20`（刻印: `SLB9670 VQ20 24 NDH1719`）
* **通信仕様**: SPI Mode 0（CPOL=0, CPHA=0）、最大43MHz（初期疎通は1〜4MHzを想定）、3.3V動作
* **ボード形状**: 市販の14-1ピン（7×2段、下段右端が塞がっている）ブレイクアウト基板。基板上に電源確認用の緑色チップLEDあり。
  * *注記*: 実物基板のパターン追跡とテスター導通確認でピン配置を特定した。フェーズ1時点の配置は MISO / SCLK / CS# の3本が誤っており、フェーズ2の診断（MISOプルテストで TPM が MISO を駆動していないことを確認）を経て修正した。以下が実機で疎通確認済みの配置。

### マイコン
* **ボード**: `ESP32-DevKitC V4`（`ESP32-WROOM-32`）
* **使用SPIバス**: VSPI（SPI3）

---

## 3. 配線仕様（配線完了・疎通確認済み）
TPMモジュールのコネクタ穴を正面から見て、**「下段の一番右が塞がっている」向き** に置いた場合のピン配列と、ESP32への接続対応表。この通りに配線済み（フェーズ2で VID/DID 読み出しに成功）。

| 列 | 1（左端） | 2 | 3 | 4（中央） | 5 | 6 | 7（右端） |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **上段** *(チップ側)* | `NC`<br>*(Pin 1・四角ランド)* | **VDD (3.3V)**<br>→ `3V3` | **RST#**<br>→ `GPIO 4` | `NC`<br>*(BIOS用電源)* | `NC`<br>*(BIOS用CS#)* | **MISO**<br>→ `GPIO 19` | `NC`<br>*(BIOS用HOLD#)* |
| **下段** *(基板端側)* | `PIRQ#`<br>*(未接続)* | **CS#**<br>→ `GPIO 5` | `NC`<br>*(BIOS用WP#)* | **GND**<br>→ `GND` | **SCLK**<br>→ `GPIO 18` | **MOSI**<br>→ `GPIO 23` | **■ 塞がり**<br>*(KEY)* |

### 接続サマリ（ESP32側）
| ESP32 | TPM | 位置 | 線の色 |
| :--- | :--- | :--- | :--- |
| `3V3` | `VDD`（通電するとTPM基板の緑色LEDが点灯） | 上段 2列目 | 赤 |
| `GND` | `GND` | 下段 4列目 | 紫 |
| `GPIO 18` | `SCLK` | 下段 5列目 | 白 / グレー |
| `GPIO 19` | `MISO` | 上段 6列目 | 茶 |
| `GPIO 23` | `MOSI` | 下段 6列目 | 緑 |
| `GPIO 5` | `CS#`（Active Low） | 下段 2列目 | 青 |
| `GPIO 4` | `RST#`（Active Low） | 上段 3列目 | オレンジ |

* ※`PIRQ#` はポーリング方式を想定し未接続。
* ⚠ **RST# は現状 TPM チップに届いていない（調査中）**: フェーズ3で判明。GPIO 4 は正しく Low/High を出力している（パッド読み返しで確認）が、RST# Low 保持中も TPM が DID_VID に応答し、Locality・Startup 状態も保持されたまま。TPM の状態は電源投入時にしかリセットされない。詳細はフェーズ3の結果を参照。

---

## 4. 開発環境
* **IDE**: PlatformIO
* **ボード設定**: `Espressif ESP32 Dev Module`
* **フレームワーク**: `Arduino`（推奨・未確定なら相談の上決定）または `ESP-IDF`
* **`platformio.ini` 基本設定案**:
  ```ini
  [env:esp32dev]
  platform = espressif32
  board = esp32dev
  framework = arduino
  monitor_speed = 921600   ; フェーズ4で 115200 から引き上げ（ファームの UART も 921600bps）


```
[x] フェーズ1: ハードウェア準備・ピン特定・配線（完了）
[x] フェーズ2: SPI疎通確認（VID / DIDの読み出し）（完了）

1〜4MHz / SPI Mode 0 で通信を開始する。

起動時に RST#（GPIO 4）でハードウェアリセットをかけ、解除後に十分なウェイト（100ms程度）を入れる。

TISレジスタ 0xD40F00（TPM_DID_VID）を読み出し、InfineonのベンダーID 0x15D1 とデバイスID 0x001B が返ることを確認する。

この段階で、TPM SPI特有の Wait State処理（4バイトのコマンドヘッダ送信後、MISOのbit 0が 1 になるまで1バイトずつクロックを送り続ける処理）を実装・検証する。

結果:
- 実装: src/tpm_tis_spi.{h,cpp}（TIS over SPI。Wait State 上限 50 バイト、超過時は CS# 解除でアボート）、src/main.cpp（疎通テスト）
- DID_VID = D1 15 1B 00（LE）→ VID 0x15D1 / DID 0x001B 一致。1MHz・4MHz 各200回連続読み出しで全件成功
- TPM_RID_0 = 0x10、TPM_ACCESS_0 = 0x81（tpmRegValidSts=1, activeLocality=0）
- MISOプルテスト（内蔵プルアップ/プルダウン各50回）で TPM が MISO を駆動していることを確認
- Wait State: 1〜4MHz のレジスタ読み出しでは TPM が Wait State を挿入せず（ヘッダ4バイト目の MISO = 0x01）、
  解除パス（bit0 が 0→1 に変わってループを抜ける）は実機未検証。タイムアウトパスは MISO 浮き状態で動作確認済み。
  → フェーズ3で TPM_STS / FIFO アクセス時の Wait State 回数を記録して検証する。
- 診断用シリアルコマンド: 'r' 再テスト / 'd' MISOプルテスト / 'w' 配線テスト（テスターで各ピン電圧確認）

[x] フェーズ3: TPM初期化と乱数取得の実装（ESP32側）（完了・課題2件あり）

（フェーズ2から持ち越し）Wait State 解除パスの実機検証。

Locality 0の取得（TPM_ACCESS レジスタ 0xD40000）。

TPM2_Startup（TPM_SU_CLEAR）の送信。

TPM2_GetRandom の送信とレスポンス回収（1回の上限が32〜48バイト程度のため、必要サイズまでループ取得）。

注意点: TPM 2.0コマンド／レスポンスはビッグエンディアンだが、一部TISレジスタ（DID_VID 等）はリトルエンディアンで返る。

結果:
- 実装（SLB9670-ESP/src/）:
  - tpm_tis.{h,cpp}: Locality 0 取得、FIFO 経由のコマンド送受信（commandReady → burstCount 単位で書き込み・Expect 確認 → tpmGo → dataAvail 待ち → ヘッダ10バイト読み → 残り読み → commandReady）。TCG PTP / Linux tpm_tis_core 準拠
  - tpm2.{h,cpp}: TPM2_Startup / TPM2_GetRandom。TPM_RC_RETRY / YIELDED / TESTING は自動リトライ
  - phase2_diag.{h,cpp}: フェーズ2の診断を main から分離
- Locality 0: TPM_ACCESS_0 0x81 → 0xA1（activeLocality=1）。TPM_STS_0 = 0x40（commandReady）
- TPM2_Startup(SU_CLEAR): 電源投入直後 `80 01 00 00 00 0A 00 00 00 00`（TPM_RC_SUCCESS）。
  以降は TPM_RC_INITIALIZE（0x100、Startup 済み）を正常扱いとして続行する
- TPM2_GetRandom: 1回の上限は **32バイト**（SHA-256 ダイジェスト長）。256バイトは8回で取得
- 1 / 4 / 10 / 20 MHz すべて PASS。簡易チェック（張り付きなし、256バイト中の異なる値 158〜170 / 期待値 約162）OK
- スループット: 1MHz 9.0 KB/s、4MHz 11.9 KB/s、10MHz 13.2 KB/s、20MHz 13.4 KB/s
  （クロックより STS ポーリング等のオーバーヘッドが支配的。UART 115200bps ≒ 11.5 KB/s と同程度）
- 診断用シリアルコマンド: 'r' フェーズ3再実行 / 'g' 乱数32バイト / 'c' クロック切替 / 'x' RST# 有効性テスト /
  'i' 起動時 Startup 結果表示 / 'h' RST# Low 保持の切替 / '2' 'd' 'w' フェーズ2診断

課題:
- **RST# がチップに届いていない（ハード側、調査中）**: 'x' テストで、RST# Low 保持中も TPM が DID_VID に応答、
  リセット前後で activeLocality・Startup 状態が変わらないことを確認。GPIO 4 のパッド読み返しは Low=0 / High=1 で ESP32 側は正常。
  → GPIO 4 から SLB9670 の RST# ピンまでの経路（ジャンパ線・コネクタ穴・基板パターン）を確認する。
  当面は TPM_RC_INITIALIZE を許容しているため乱数取得には支障なし（TPM の状態リセットは電源再投入のみ）。
  - **優先度: 低（保留）**。ESP32 の再起動ボタン（EN）は ESP32 のみをリセットし、TPM は 3.3V 給電が続くため状態を保持する。
    RST# は「TPM だけを初期化する」手段だが、乱数取得の評価では以下の理由でほぼ不要と判断した。
    - GetRandom は TPM の状態に依存せず、Startup 済み（TPM_RC_INITIALIZE）も正常扱いで続行できる
    - コマンド途中の中断は TPM_STS.commandReady 書き込みでソフト的に回復できる（transmit() が毎回実施）
  - RST# が必要になるのは TPM のハングや故障モード（TPM_RC_FAILURE）からの復旧時のみ。その場合は USB 抜き差しで復旧する。
    フェーズ5の長時間テスト等で実際に問題が出たら、RST# 経路の調査、または ESP32 から TPM 電源を入り切りする回路（P-ch MOSFET 等）を検討する。
- **Wait State は実機で一度も発生せず**: 1〜20MHz の合計約1.5万フレームで TPM が Wait State を挿入しなかった。
  解除パスは実機未検証のまま（処理は Linux tpm_tis_spi と同等。万一発生して解除されない場合も 50 バイトでタイムアウトする）。
  モックによるプログラム単体の検証は行わない方針。

[x] フェーズ4: UART通信プロトコルとPC側ツールの作成（完了）

オンデマンド型（PCからの要求バイト数に応じて返却）またはストリーミング型の設計。

必要に応じてUARTボーレートを引き上げ（例: 921600bps）。

PC側受信ツール（Python pyserial や Go 等）の作成。

結果:
- 方式: **オンデマンド型**を採用。取得速度の上限は TPM 側（約 12〜13 KB/s）なので、ストリーミング型にしても速くならず、
  オンデマンド型の方が取得量の管理・エラー時の再送が単純になるため。
- UART: **921600bps**（115200bps ≒ 11.5 KB/s では TPM より遅くなるため引き上げ）
- 起動時の動作: RST# パルス → Locality 0 取得 → TPM2_Startup のみ行い、要求待ちになる（フェーズ3の全テストは 'r' で実行）。
  起動時に 1 行の状態表示（テキスト）を出す。
- 実装: SLB9670-ESP/src/bridge.{h,cpp}（フレーム処理）、pc/slb9670_rng.py（PC側ツール、Python 3 + pyserial）

UART プロトコル（v1。数値はすべてリトルエンディアン、CRC は CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF）:

| 方向 | フレーム | CRC 対象 |
| :--- | :--- | :--- |
| 要求（PC → ESP32） | `A5` \| CMD(1) \| LEN(2) \| PAYLOAD(LEN) \| CRC16(2) | CMD〜PAYLOAD |
| 応答（ESP32 → PC） | `5A` \| CMD(1) \| LEN(2) \| PAYLOAD(LEN) \| STATUS(1) \| DETAIL(4) \| CRC16(2) | CMD〜DETAIL |

- STATUS / DETAIL を末尾に置くことで、乱数を TPM から 32 バイト取得するごとに送信できる（TPM の処理時間と UART 送信時間が重なる）。
  途中で失敗した場合は残りを 0 で埋めて長さを合わせ、STATUS でエラーを返す（PC 側はデータを破棄する）。
- `A5` 以外の 1 バイトはテキスト診断コマンド（'r' 'g' 'c' 'x' 'i' 'h' '2' 'd' 'w'）として扱う。
  壊れたフレームを受けた場合は、残りのバイトをコマンドと誤認しないよう、入力が 50ms 途切れるまで読み捨てる。

| CMD | 名前 | 要求 PAYLOAD | 応答 PAYLOAD |
| :--- | :--- | :--- | :--- |
| `0x01` | INFO | なし | 21 バイト: u8 プロトコル版 \| u16 VID \| u16 DID \| u8 RID \| u32 SPIクロック[Hz] \| u32 起動時 Startup の rc（未実行は 0xFFFFFFFF）\| u8 TPM準備完了 \| u16 1要求あたり最大バイト数 \| u32 UARTボーレート |
| `0x02` | GET_RANDOM | u16 バイト数（1〜4096） | 乱数（指定バイト数） |
| `0x03` | REINIT | なし | なし（Locality 0 再取得 + TPM2_Startup。DETAIL = TPM の rc） |

| STATUS | 意味 | DETAIL |
| :--- | :--- | :--- |
| `0x00` | OK | 0（REINIT は TPM の rc） |
| `0x01` | BAD_CRC（要求の CRC 不一致） | ESP32 側で計算した CRC |
| `0x02` | BAD_LENGTH | 受け取った長さ |
| `0x03` | UNKNOWN_COMMAND | CMD |
| `0x04` | TRANSPORT_ERROR（SPI / TIS 層の失敗） | tpm::Status の値 |
| `0x05` | TPM_ERROR（TPM がエラーの rc を返した） | TPM の rc |
| `0x06` | FRAME_TIMEOUT（要求フレームが途中で途切れた） | 0 |

- GET_RANDOM で TPM が失敗した場合、ESP32 は Locality 再取得 + Startup を 1 回行ってから再試行する。
- PC 側ツールは、CRC 不一致・タイムアウト・BAD_CRC・FRAME_TIMEOUT の場合に最大 3 回まで再送する。
  ポートを開くときに DTR/RTS を操作しないため、ESP32 はリセットされない（自動リセット回路を動かさない）。

PC 側ツールの使い方（`pip install -r pc/requirements.txt`）:
```
python pc/slb9670_rng.py --port COM16 info                       # デバイス / TPM 情報
python pc/slb9670_rng.py --port COM16 get 64 --hex               # 16進ダンプ表示
python pc/slb9670_rng.py --port COM16 get 1048576 -o random.bin  # ファイルに保存（進捗表示あり）
python pc/slb9670_rng.py --port COM16 get 4096 > random.bin      # 標準出力にバイナリ出力
python pc/slb9670_rng.py --port COM16 bench --bytes 65536        # スループット計測
python pc/slb9670_rng.py --port COM16 reinit                     # Locality 再取得 + Startup
```

実機での確認結果（SPI 4MHz / UART 921600bps）:
- info: VID 0x15D1 / DID 0x001B / RID 0x10、TPM準備完了 = yes
- スループット: **12.8 KB/s**（64KB の bench）。フェーズ3で測った TPM 単体の速さ（約 12.7 KB/s）とほぼ同じで、UART がボトルネックになっていない
- 256KB をファイルに取得: 256 種類の値がすべて出現、各値の出現回数 931〜1110（期待値 1024）、エントロピー 7.9993 bit/byte（詳しい評価はフェーズ5）
- 異常系 11 項目すべて PASS: CRC 不一致、未定義コマンド、範囲外の長さ（0 / 4097 / payload 1 バイト）、途中で途切れたフレームとその後の復帰、
  先頭のゴミバイト、テキストコマンド（'i'）との併用、端数サイズ（1 / 31 / 32 / 33 / 63 / 64 / 65 / 4095 / 4096 バイト）
- テキストのフェーズ3テスト（'r'）も 921600bps で PASS（RST# の警告あり。既知の課題）
- 未確認: GET_RANDOM の途中で TPM が失敗したときの処理（0 埋め + エラー返却 + 再初期化）は、実機で失敗を起こせないため未確認

[x] フェーズ5: 動作確認と乱数品質・性能の検証（完了）

0x00 / 0xFF 張り付きや固定パターンのループがないか確認。

バイト分布やエントロピー計算（ent ツール等）による統計的チェック。

結果:

**方法**
- サンプル: TPM から **12.5MB（13,107,200 バイト）** を連続取得（SPI 4MHz / UART 921600bps）。
  NIST SP 800-22 が推奨する「100万ビット × 100 系列」の量。比較対象として同じサイズの `os.urandom` も同じ解析にかけた。
- 解析ツール: `pc/analyze_random.py`（Python + numpy / scipy。ent・dieharder は未インストールのため自作）
  - [A] ent 相当の指標（エントロピー、χ²、平均、モンテカルロ π、系列相関）
  - [B] 張り付き・固定パターン（同一バイトの連続、0x00 / 0xFF の連続、32 / 16 / 8 バイト単位の重複、4 バイト誕生日衝突、自己相関 ラグ 1〜8192）
  - [C] NIST SP 800-22 rev1a の 12 検定（Frequency, BlockFrequency, CumulativeSums 順/逆, Runs, LongestRun, Rank, FFT,
    ApproximateEntropy, Serial ×2, Universal）。判定は NIST の基準（合格率 ≥ 0.9602 かつ p 値一様性 P-value_T ≥ 0.0001）
- 検定実装の検証（`python pc/analyze_random.py --selftest`）: SP 800-22 本文の計算例 9 件と、付録 B の「e の2進展開 100万ビット」の
  p 値 11 件をすべて再現（6 桁一致）。照合値は SP 800-22 rev1a の PDF から抽出して確認した。
  - 仕様書との差異 2 点は STS（NIST 公式実装）に合わせた: Rank の確率は近似値（0.2888 等）でなく厳密値、
    CumulativeSums の総和範囲は C の整数除算（0 方向切り捨て）。いずれも実用サイズのデータでは結果にほぼ影響しない。
  - Universal の計算例（2.9.8）は本文の定義と異なる σ で計算されているため、統計量 f_n の一致で確認した。

**品質の結果**（TPM / os.urandom）

| 指標 | TPM (SLB9670) | os.urandom | 理想値 |
| :--- | :--- | :--- | :--- |
| エントロピー | 7.999984 bit/byte | 7.999984 | 8 |
| χ²（255 自由度） | 289.58（p = 0.067） | 289.79（p = 0.066） | p が 0.01〜0.99 |
| 平均 | 127.5075 | 127.5160 | 127.5 |
| 1 の比率（ビット） | 0.499998 | 0.500071 | 0.5 |
| モンテカルロ π の誤差 | 0.021 % | 0.058 % | 0 |
| 系列相関 | -0.000055 | +0.000126 | 0 |
| 同一バイトの最長連続 | 3 | 3 | 期待値 3〜4 |
| 0x00 / 0xFF の個数（期待 51,200） | 51,077 / 51,005 | 51,340 / 51,366 | |
| 0x00 / 0xFF の最長連続 | 3 / 3 | 2 / 3 | |
| 32 / 16 / 8 バイト単位の重複 | 0 / 0 / 0 | 0 / 0 / 0 | 0 |
| 4 バイト誕生日衝突（期待 1250） | 1,241（p = 0.81） | 1,278（p = 0.44） | |
| 自己相関（ラグ 1〜8192, 全データ） | 最大 z = -3.70（補正後 p = 1.00） | 最大 z = +3.96（p = 0.61） | |
| NIST 12 検定 | **全 PASS**（合格率 97〜100/100） | 全 PASS（97〜100/100） | |

- **0x00 / 0xFF の張り付き、固定パターンの繰り返し、周期性は見つからなかった。** GetRandom 1 回分（32 バイト）単位の重複も 0。
  全指標が os.urandom と同等の範囲に収まった。
- 自己相関の経緯: 最初は先頭 4MB のみで検査し、ラグ 6064 で z = -4.87（補正後 p = 0.009）と NG が出た。
  検定に使っていない残り 2 区間でラグ 6064 を再検査すると z = -0.70 / +0.46 で再現せず、別区間で出たラグ 6258 も再現しなかった。
  12.5MB 全体では最大 z = -3.70（p = 1.00）と、データを増やすと消えたため、統計的ゆらぎと判断した。
  先頭 4MB に限っていたのはメモリ節約のためで根拠がなかったので、解析ツールは最大 16MB を使うように変更した。

**安定性・性能の結果**
- 長時間連続動作: 12.5MB を 17.2 分で取得。要求 3,200 回で **再送 0 回・エラー 0 回**、1 要求（4096 バイト）の最大応答時間 344 ms。
  RST# なしでも TPM が固まることはなかった。
- SPI クロック別スループット（ブリッジ経由、64KB）:

| SPI クロック | 1 MHz | 4 MHz（既定） | 10 MHz | 20 MHz |
| :--- | :--- | :--- | :--- | :--- |
| スループット | 9.1 KB/s | 12.7 KB/s | 13.3 KB/s | 14.3 KB/s |

- 要求サイズ別の応答時間（中央値）: 32 バイト 6.0 ms、256 バイト 23.1 ms、4096 バイト 320 ms
- クロックを 5 倍にしても 13% 程度しか速くならない。時間の大半は SPI 転送ではなく、
  TPM のコマンド処理と TPM_STS のポーリング（GetRandom 1 回あたり約 27 フレーム）にかかっている。

**評価の限界**
- 統計検定は「偏りやパターンが検出されない」ことを示すもので、予測不可能性（暗号学的な安全性）を証明するものではない。
  TPM 2.0 の乱数は TPM 内部の DRBG を通して出力されるため、統計的な性質が良いのは前提どおりの結果。
- NIST SP 800-22 の 15 検定のうち、Non-overlapping / Overlapping Template、Linear Complexity、Random Excursions（Variant）の 4 種は未実装。
- dieharder や TestU01 BigCrush は GB 単位のデータが必要（1GB の取得に約 22 時間）なため実施していない。

PC 側の解析コマンド:
```
python pc/slb9670_rng.py --port COM16 get 13107200 -o tpm.bin   # 12.5MB 取得（約 17 分）
python pc/analyze_random.py tpm.bin                            # 品質レポート（約 1 分）
python pc/analyze_random.py --selftest                         # 検定実装の自己検証
```
```