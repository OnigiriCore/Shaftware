# EV80L65A と LAN9253 を TwinCAT 3 で評価する手順

2026-12-17 ｜ 対象は dsPIC33AK512MPS512 上の仮想2軸。最初の試験は FreeRun。

**オフライン検証済み。実機は未接続。** 生成するファームは通信を開始する。
物理PWM、ADC、ゲートドライバの制御実装はリンクしない。インバータと実モータは接続しない。
最初は隔離した評価系で TwinCAT の I/O から直接 PDO を扱う。NC 軸や実モータの設定は範囲外。


## 1　機材と接続の前提

DIM は EV80L65A。ベースは EV74H48A、ソケットは **mikroBUS B** を採用。
LAN9253 側の構成例として、外部 MCU 用 J2 を持つ EV83U94A
（EVB-LAN9253-ADD-ON、DS50003052B）を仮定した。直接差し込む Click 基板ではない。
両基板の電源を切り、現物の基板番号、改版、1番ピン、信号名、IO 電圧を照合する。

| SPI1 信号 | mikroBUS B | DIM | MCU | EV83U94A J2 の想定 |
|---|---|---|---|---|
| CS、負論理 | 3 | 33 | RB12 / RP29 | 2 SCS# |
| SCK | 4 | 35 | RF9 / RP90 | 5 SCK |
| MISO | 5 | 37 | RF8 / RP89 | 3 SO |
| MOSI | 6 | 39 | RF11 / RP92 | 4 SI |
| 共通 GND | GND | — | — | 6 GND |

- 3.3 V IO。J2-1 は 3V3。給電元と供給能力を確認するまで電源同士を結線しない。
  USB、外部電源や EL9800 等からの二重給電、別ホストとの同時駆動を避ける。
  ESC リセットの解放と CS のプルアップを確認。リセット操作は基板側で行う。
- EV83U94A はガイドの表 2-5〜2-7 と回路図で SPI 用 J1 1–2、SW2 Up を確認。
  DIGIO が既定。実物が別基板なら上表の J2、ジャンパ、EEPROM 容量を転用しない。
- U2 は回路図上 24FC512 の想定。512 kbit = 65536 byte。外部 EEPROM を有効にし、
  E2PSIZE は容量と合わせる。PDI_SELECT は **0x80**（間接 SPI）。0x05、0x82、GPIO、
  EEPROM エミュレーションには対応しない。LAN9253 の通常 READ、ダミー 0 前提。
- FreeRun は IRQ と SYNC 配線を使用しない。Sync0 版は 0x0151 の AL event 経由で
  ポーリングする。外付け IRQ の応答時間を保証しない。SYNC0 出力の競合も確認する。

## 2　同じ設定からファーム・ESI・SII を生成する

リポジトリ直下で実行。検証環境は Linux、Python 3、GCC、XC-DSC 4.00、
dsPIC33AK-MP_DFP 1.6.273、手元で展開した正規 SSC V5.13。
`XCDSC_ROOT` は bin の親、`DSPIC33AK_MP_DFP_ROOT` は xc16 と pdsc があるパックのルート、
`SSC_ROOT` は src の親に設定する。外部 SSC はハッシュ照合し、原本を変更しない。
XSD 検証には lxml と依存 XSD を揃え、`ESI_XSD` に EtherCATInfo.xsd のパスを設定する。
下記は Bash 用。Windows で使うのは生成したファイルと照合ツール。

```bash
python3 tools/twincat_lab.py --ssc-root "$SSC_ROOT" --fixture --xsd "$ESI_XSD"
python3 tools/twincat_lab.py --ssc-root "$SSC_ROOT" --fixture --xsd "$ESI_XSD" --sync0
python3 -m unittest discover -s tests/ssc -v
python3 tools/build_ssc_host.py --ssc-root "$SSC_ROOT" --virtual-axes --sanitizers
python3 tools/build_ssc_host.py --ssc-root "$SSC_ROOT" --virtual-axes --sync0 --sanitizers
```

これで生成する `build/twincat/offline-only/` は**書込み禁止**。Vendor / Product / Revision /
Serial の試験値は順に FFFFFFFF / FFFFFFFE / FFFFFFFD / 10203040（16進）。
これらはメーカーの ID でも ETG 割当の確認済み ID でもない。
XSD 引数を省略すると manifest の xsd は NOT_RUN。手元の TwinCAT 用 XSD でも再確認する。

### 実機向け候補に切り替えるとき

既存 EEPROM を全容量バイナリで退避し、復旧方法とファイルのハッシュを確保しておく。
実際の基板の PDI、ポート数・配線、容量、ConfigData と使用可能な ID を確認する。
既存評価ボードのメーカー ID の流用は前提にしていない。
以下を Git 管理外の JSON にし、null を実値に、容量と ConfigData を基板に合わせて変更する。
この例の ConfigData は試験用の先頭14バイト。既存 SII の全カテゴリを保持するツールではない。
独自校正データ、ブートストラップなどを含む EEPROM はこのイメージで上書きしない。

```json
{
  "device": "33AK512MPS512",
  "route": "EV80L65A-mikroBUS-B",
  "sync0": false,
  "vendor_name": null,
  "vendor_id": null,
  "product_code": null,
  "revision": null,
  "serial": null,
  "eeprom_bytes": 65536,
  "config_data": "8002000000000000000000000000"
}
```

ID は整数または 0x 付き文字列。Vendor、Product、Revision は非ゼロ。
Sync0 用は別 JSON と別の識別可能な Revision を使い、sync0 を true に変更。
仮の ConfigData は `8002000c00000000000000000000`。0x0151 の上位6ビットが
0x0C 相当、0x0982–83 は 0（読出し応答方式）。同じ ID の ESI を二重に登録しない。

```bash
python3 tools/twincat_lab.py --ssc-root "$SSC_ROOT" --profile "$PROFILE" --xsd "$ESI_XSD"
bundle=build/twincat/candidate/33ak512mps512-virtual
python3 tools/verify_twincat_lab.py "$bundle"
```

`PROFILE` は上で確定した JSON のパス。Sync0 は生成時に `--sync0` を追加しフォルダ末尾も
`-sync0` にする。同じ checkout のビルドは直列に実行する。
`lab.hex`（dsPIC）、`lab.xml`（TwinCAT ESI）、`lab.bin`（LAN9253 SII）、
`dictionary.log`（ホスト SSC での SDO 応答）、`manifest.json` を一式で扱う。
manifest のない中間ファイルは使用しない。生成失敗、照合不一致、XSD 未確認なら止める。
ELF、map、ビルド証跡は `build/33ak512mps512-virtual[-sync0][-spiN]/` にある。別ビルドで上書きされる。
Git に SSC、生成ファイル、顧客データを追加しない。

### SPI1 の高速版を選ぶ

既定はリセット FRC の **2 MHz**。下表の順で、同じ基板・指令・周期で比較する。
SCK はビルド時に固定する。最初の 2→8 MHz では CPU とサンプリング点も変わる。
SCK だけの効果は 8〜24 MHz 間で見る。

| 公称 SCK | CPU / FP (MHz) | SPI1BRG | SMP | 132 B のクロック時間 |
|---|---|---|---|---|
| 2 MHz | 8 / 4 | 0 | 0 | 528 µs |
| 8 MHz | 192 / 96 | 5 | 1 | 132 µs |
| 12 MHz | 192 / 96 | 3 | 1 | 88 µs |
| 16 MHz | 192 / 96 | 2 | 1 | 66 µs |
| **24 MHz** | **192 / 96** | **1** | **1** | **44 µs** |

高速版は FRC 8 MHz × 120 ÷ 5 ÷ 1。SPI1 は MCLKEN=0、SCK = FP / (2 × (BRG+1))。
PPS 使用時の上限は 25 MHz。SPI2 専用端子の 50 MHz はこの配線に適用できない。
LAN9253 の通常 READ は 30 MHz 上限。FRC の周波数誤差を +2% としても SCK は
24.48 MHz、CPU は 195.84 MHz。PLL は FRC の絶対精度を改善しない。

FreeRun の 24 MHz 候補を生成する例。実機は必ず 2 MHz から確認する。
高速版の出力先に `-spi8`、`-spi12`、`-spi16`、`-spi24` が付く。
Sync0 なら末尾は `-sync0-spi24` など。同じ速度・同期方式の再生成で上書きされる。

```bash
python3 tools/twincat_lab.py --ssc-root "$SSC_ROOT" --profile "$PROFILE" --xsd "$ESI_XSD" --spi-mhz 24
bundle=build/twincat/candidate/33ak512mps512-virtual-spi24
python3 tools/verify_twincat_lab.py "$bundle"
```

照合ツールは ELF シンボルから記録したアドレスで HEX 内の公称 MHz を確認する。
旧版で周波数情報がない一式は再生成する。SCK だけを変えた場合は ESI と SII の
SHA-256 が従来と一致することを確認する。SII が同一で読戻し済みなら SPI 速度変更のための
EEPROM 再書込みは不要。速度は書き込んだ dsPIC 側 HEX で決まる。

## 3　ここから実機担当が実施する HIL

1. 隔離した Windows 評価機の TwinCAT 3 でまず FreeRun の candidate のみを使う。
   ESI ディレクトリの代表例は `C:\TwinCAT\3.1\Config\Io\EtherCAT`。
   `lab.xml` を配置して XAE を再起動し、オフラインのデバイス一覧で型名・Revision・PDO を確認する。
   XML エラーや旧 OnlineDescription との競合があれば中断。デバイスの置換を強行しない。
2. バックアップ取得後に、基板に適した方法で確認済み SII と HEX をそれぞれの対象に反映する。
   TwinCAT の ESI からの EEPROM 再生成と raw イメージ書込みは別手段。
   この試験でバイト一致を要求するのは raw の `lab.bin` を使用した場合。
   全容量読戻し後、`python3 tools/verify_twincat_lab.py "$bundle" --readback "$DUMP"` で照合する。
   異常時は最初の不一致位置を確認し、再書込みを繰り返さない。
3. ESC と MCU のリセット後にデバッガで下記の段階を確認。通信専用 NIC を使い、
   TwinCAT Config モードで EtherCAT IN 側から Scan。まず PREOP で
   CoE の 0x1008 と 0x1018:01〜04 を確認。ESI・SII・ビルドの ID と一致しなければ中断する。
4. 0x1C12 は 1600h,1610h、0x1C13 は 1A00h,1A10h の各2個。
   0x6502 と 0x6D02 は 0x380。固定割当で、旧モジュール選択 0xF030 と PDO 再設定を行わない。
   SM0/1 は 0x1000/0x1080 各128 B、SM2/3 は 0x1100/0x1400 各26 B。
5. 入出力を周期タスクにリンクし全出力を 0 にする。初回は FreeRun、周期 20 ms を提案。
   周期データを交換し SAFEOP から OP へ。AL Status Code=0、WcState=0、リンク安定を確認。
   値が更新されない、WcState が 0 以外、AL エラー、通信タイムアウトなら指令を送らず診断する。
   送信周期は実測したサービス時間に余裕を持たせる。20 ms は保証値ではない。

### 周波数を上げる前の判定

1. 出力を 0、FreeRun で開始する。通常の PDI 初期化に先立ち `BYTE_TEST` が
   初めて一致してからさらに 256 回連続で検査する。初回待ちを含む予算は公称 1 秒。
   途中の不一致はその場で停止する。`ak_ssc_probe_ok=256`、`ak_ssc_spi_mhz` が
   選択値と一致、段階 5 到達を確認する。読出しのみで、書込み品質は別途確認。
2. オシロで両端の SCK、CS、MISO、MOSI を確認する。CS のセットアップとホールド各 5 ns 以上、
   非選択 50 ns 以上。3.3 V / 30 pF で LAN9253 のデータ有効は最大 9 ns、出力ホールドは最小 0 ns。
   MCU の SP40、SP41 と実配線遅延を照合する。24 MHz の半周期は 20.83 ns。
   高速版の SMP=1 では特に次ビットへの切替付近のホールドを確認する。
3. 同一の PDO 列で OP、AL Status Code=0、WcState=0、符号・値・周期更新を確認する。
   起動試験を通っても FIFO バースト、SDO、DC で異常があれば昇速しない。
   目標と Controlword を 0、SAFEOP に戻し、ひとつ前の確認済み HEX で再確認する。
4. 記録する値は `ak_ssc_probe_raw_ticks`（256 回の合計）、`ak_ssc_spi_ok`、
   `ak_ssc_spi_bytes` と `ak_ssc_spi_raw_ticks`（成功した SPI 呼出しのバイト数と所要時間の累計）。
   raw は 2 MHz 版で 0.5 MHz、高速版で 12 MHz。区間の実効 Mbit/s は
   `8 × Δbytes × raw周波数[MHz] / Δraw_ticks`。差分は 32 bit 符号なし、分母非ゼロ、
   1 周未満で取る。SPI 外の処理や待機を含む周期性能は別に測る。
   `ak_ssc_peak_ticks` は全版で公称 2 µs 単位。長時間のデバッガ停止後はリセットして再試験。

### TwinCAT の I/O と仮想軸の操作

以下は各軸の先頭からのバイト位置。軸1は +0、軸2は +13、軸2のオブジェクトは +0x800。
リトルエンディアン、隙間なし。PLC で通常の構造体のアラインメントを仮定せず、まず項目ごとにリンクする。

| バイト | 型 | TwinCAT 出力 → RxPDO | TxPDO → TwinCAT 入力 |
|---|---|---|---|
| 0 | UINT | 6040 Controlword | 6041 Statusword |
| 2 | DINT | 607A 目標位置 | 6064 位置 |
| 6 | DINT | 60FF 目標速度 | 606C 速度 |
| 10 | INT | 6071 目標トルク | 6077 トルク |
| 12 | SINT | 6060 モード | 6061 モード表示 |

- 指令値 0 で軸1を CSP=8、軸2を CSV=9 にする。各段で `Statusword AND 16#006F` を見る。
  Controlword 0x06 で 0x21、0x07 で 0x23、0x0F で 0x27 を確認してから次へ進む。
  モード表示が合わない場合は両軸 0、強制値を解除して中断。
- 軸1の目標位置 +1000、軸2の目標速度 −4000 を与える。
  軸1は +1000 へ近づき、軸2は負回転となることを確認。
  次にゼロ指令でモードを CST=10 に揃え、表示を確認後、目標トルク +350 と −200 を与える。
  両軸で異符号の帰還が得られることを確認する。
- 軸1だけ 0x02 とし、Quick Stop に入ること、速度・トルクがゼロになり軸2が続くことを確認。
  試験終了時は両軸の目標と Controlword を 0 にし、強制値を解除して SAFEOP に戻す。
- 異常試験は仮想軸限定。ウォッチドッグを有効にし、評価系で周期データ断を起こして
  AL コードと WcState を記録する。再開前に必ず指令を 0 にする。
  断線中は TwinCAT の入力が最後の値を保持し得る。復帰後に SDO で確認する。
- FreeRun が安定したら、別の Sync0 用一式で再実施。DC の基準クロックを確認し、
  Sync0 の割当は 0x0300、周期係数は 1。モデル試験は 10 ms。
  実機でサービス時間に余裕がない場合は周期を延ばし、同期喪失やジッタを記録する。
  両プロファイルの firmware、SII、ESI を混ぜない。

## 4　止まった場所を特定する

`ak_ssc_status` が 0 以外なら下記の段階で停止している。
通信異常でラッチした場合は原因を除去し MCU と ESC をリセットする。停止したデバッガは周期を乱す。

| ak_ssc_stage | 見る場所 |
|---|---|
| 1 | FRC、必要時 PLL1、CLK1、Timer1。FP 4 または 96 MHz、1/8 分周。切替失敗時は停止 |
| 2 | ピン、PPS 読戻し、SPI1 mode 0、MSB first、ソフト CS、SCK と manifest の照合 |
| 3 | 0x0064 BYTE_TEST=0x87654321、0x0074 READY bit27、ESC 0x0140=0x80、電源とストラップ |
| 4 | 0x0141 bit0=0、0x0151、0x0982–83、SSC 初期化、固定割当、メモリプール |
| 5 | ak_ssc_loops と ak_ssc_spi_ok が増えるか、ak_ssc_al_status、ESC 0x0130/0x0134、SM、WcState |

`ak_ssc_peak_ticks` はサービス1呼出しの観測ピーク。周期全体の最悪時間ではない。
初回記録には実機型番と改版、使用した manifest、TwinCAT ビルド、NIC、周期、AL/WcState、
0x1018、両軸の指令・帰還、SPI と時間基準の実測、エラー時の最初の遷移を残す。

## 5　今回の検証範囲

- XC-DSC v4.00.00 + MP_DFP 1.6.273。MPS512 固有のヘッダとリンカを使用。
  仮 ID の 5 速度 × FreeRun / Sync0 を検証。program / data は
  2 MHz で FreeRun 47,088 / 11,860 B、Sync0 50,588 / 11,890 B。
  24 MHz で FreeRun 47,796 / 11,864 B、Sync0 51,296 / 11,894 B。
  ELF、map、HEX 生成、HEX レコード検査、強未解決シンボル 0。スタック予約 4096 B、
  最大使用量未計測。外部 SSC 警告は各26件・25件。未実装ランプの警告や SDO 処理の
  8 bit 縮小警告4件を含む。原本は変更せず、リポジトリ側 C は警告をエラー化。
- ホストでは本物の SSC 5.13 を使い、SPI の先をモデル化した。
  ASan/UBSan で FreeRun 12、Sync0 10、既存版 10 シナリオ成功。リーク検出は無効。
  0x1008、0x1018、SM 割当と PDO 全20項目を SDO で読み、ESI・SII と照合。
  ESI は公開の EtherCATInfo.xsd と依存 XSD で検証。tests/ssc のオフライン試験を実施。
  64 KiB 仮設定と 2 KiB 合成 JSON の両方で生成を試験。1ビット改変した模擬読戻しは拒否した。
- 両軸の仮想制御は MCU_HAL の C 電流制御と簡易三相 RL・慣性モデルを使う。
  受理した新しい SM2 出力ごとに仮想時間を 1 ms 進める。実時間との一致は前提にしない。
  250 更新で CSP +1000 / CSV −4000、続く45更新で CST +350 / −200 を観測。
  Immediate Quick Stop、未対応モード抑止、SM 長違い、PDI エラー、時計異常を試験。
  ウォッチドッグ断で 0x001B、模擬 Sync0 を45 ms 停止して 0x002C。いずれも SAFEOP+ERROR。
- PRAM は転送長1〜128、先頭ずれ0〜3、FIFO供給1〜16 DWORD の8192通りを往復。
  FIFO の準備が整ったモデルで 26 B 往復は SPI 12取引、132 B。理想クロック時間は
  2 MHz の 528 µs から 24 MHz の 44 µs。CS 間隔、FIFO 待ち、CSR、SSC、FOC は別途必要。
  SPI1 の 4 バイト FIFO は別のレジスタモデルで長さ 1〜35、送受信バッファの有無、遅延、
  オーバーラン、タイムアウト、時計異常、桁あふれ、256 読出しの各位置の誤値を検査。
- 実 TwinCAT の XML 読込み、EtherCAT フレーム、実チップ・実 EEPROM、OP 維持、
  DC 精度、適合性、物理モータ制御はいずれも未確認。ホストの結果は実機合格を意味しない。

### 仮想軸の追従誤差と応答

同一指令列を開発時の旧モデルと比較。下表は FreeRun での TxPDO 読戻し。
各指令を 700 更新保持し、末尾 128 更新の 2 軸最大絶対誤差を示す。整定は
誤差が `max(2, floor(|指令| / 100))` 以下に収まり、以降 700 更新目まで外れない最初の更新。
単位は PDO の整数最小単位と受理した更新数。逆方向の指令をもう一方の軸に同時に与えた。

| 指令（軸1） | 末尾最大誤差 旧→新 | 整定更新 旧→新 | 最大オーバーシュート 旧→新 |
|---|---|---|---|
| CSP +1000 | 1 → 0 | 207 → 84 | 0 → 0 |
| CSV +4000 | 309 → 0 | 700 以内に未整定 → 21 | 576 → 1 |
| CSV +4000 から −4000 | 309 → 0 | 700 以内に未整定 → 23 | 1099 → 1 |
| CST +350 | 1 → 0 | 48 → 3 | 0 → 0 |

- 速度は既知の粘性負荷に対するフィードフォワードと、偏差が小さい領域で積分する PI 制御。
  速度の端数を 1/64 単位で保持して位置積算と速度帰還に使用。仮想 PWM の量子化も細かくし、
  正規化した電圧ゲインを維持。モデルと制御器の両方を変えた比較で、実機用のゲインではない。
- `tracking.log` は SSC と模擬 ESC を通した各モード 10 指令、2 軸。FreeRun、Sync0 とも
  微速 ±1、反転、停止を含む全指令で末尾最大誤差 0。ログの last_out は最後に許容帯を外れた更新。
- `sweep.log` は FreeRun の OP 到達後、アプリの入出力と演算を直接呼び出す別試験。
  固定シードの擬似乱数を使い、CSP ±3500、CSV ±20000、CST ±1000 の範囲から各 4096 指令
  （2 軸合計、重複あり）を評価。末尾の計 1,572,864 点で非ゼロ誤差 0。
  通信時間、指令変更直後の偏差、連続軌道追従、負荷変動時の精度はこの値に含まない。
- 再現時は第 2 節のホスト試験を使う。ログは `build/ssc-host-sanitized-virtual[-sync0]/` に出る。

## 参照資料（2026-12-17 確認）

- Microchip DS70005591D
  [PLL1 設定例](https://onlinedocs.microchip.com/oxy/GUID-E48B4A26-F201-4F0A-BCBA-16461582816A-en-US-4/GUID-8714607D-251D-4450-952A-40E581B2BEC8.html)、
  [SPI1 クロックと FIFO](https://onlinedocs.microchip.com/oxy/GUID-E48B4A26-F201-4F0A-BCBA-16461582816A-en-US-4/GUID-89077DD6-48FA-4D70-BC0B-0A9EDEE31966.html)、
  [電気仕様、表 40-32](https://onlinedocs.microchip.com/oxy/GUID-E48B4A26-F201-4F0A-BCBA-16461582816A-en-US-4/GUID-599E34E0-5E4F-4E4A-B340-23E0D25E38D2.html)
- [EV80L65A](https://www.microchip.com/en-us/development-tool/EV80L65A) と
  [DS70005563A 表1・表2](https://ww1.microchip.com/downloads/aemDocuments/documents/MCU16/ProductDocuments/InformationSheet/dsPIC33AK512MPS512-General-Purpose-DIM-Info-Sheet-DS70005563.pdf)
- [EV83U94A](https://www.microchip.com/en-us/development-tool/EV83U94A) と
  [DS50003052B 2.2.9.2、2.2.11、付録 A](https://ww1.microchip.com/downloads/aemDocuments/documents/UNG/ProductDocuments/UserGuides/EVB-LAN9253-ADD-ON-for-Beckhoff-EL9800-UG-50003052.pdf)
- [LAN9253 DS00003421B 9.2.5、9.2.6、11.10、11.15](https://ww1.microchip.com/downloads/aemDocuments/documents/UNG/ProductDocuments/DataSheets/LAN9253-Data-Sheet-DS00003421.pdf)
- [Beckhoff ESI](https://infosys.beckhoff.com/content/1033/el2068/1036998411.html)、
  [WcState](https://infosys.beckhoff.com/content/1033/b110_ethercat_optioninterface/1984417163.html)、
  [ETG Vendor ID](https://www.ethercat.org/en/vendor_id.html)
- [検証に使用した公開 XSD の所在](https://github.com/synapticon/siitool/tree/master/examples/ModulesSlots_DS402_Simple)。
  EtherCATInfo.xsd と EtherCATBase.xsd の Git blob は順に
  `74d3fc70dee62d3d269191eceeea447fd61ed21c` と `f333ce23639724f9a5d3fa69037f5d64eb9db14a`。
  実際に使用する TwinCAT 配布版の代用保証はない。
