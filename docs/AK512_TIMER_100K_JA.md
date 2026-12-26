# dsPIC33AK512MPS512 + LAN9253　仮想2軸の100 kHz電流制御

2026-12-26　**2軸まとめて10 µs周期**。SCCP1の割込みで電流演算と仮想負荷を進める。
速度制御は10 kHz、位置制御は4 kHz。EtherCATの更新周期は独立している。
仮IDのオフライン実験専用で、実機への書込みは禁止。物理PWM・ADC・電力段は使用しない。
通常の [TwinCAT評価手順](EV80L65A_TWINCAT_HIL_JA.md) は従来のプロファイルを使う。

## どこを変えたか

- [制御と受け渡し](../compat/ssc/virtual_axes.c)　両軸の指令を同時に反映する。モード変更時はまず2軸を非稼働にし、割込みを許した状態で初期化する。再開前に受信時刻を確認する。位置と速度の更新が重なる時刻もずらさない。
- [仮想負荷専用のFOC](../compat/ssc/shaft_foc.h)　位置1カウントが電気角4刻みという条件を使い、汎用HALの補間値から4,097点の表を生成する。固定バスと仮想PWMの演算を短縮した。物理制御には適用しない。
- [PI接続](../experiments/shaft/r9_current.c)　各軸のd/q設定を初期化時に用意し、停止後の積分値はHALから毎回読み直す。外部R9のPI関数を無変更で別コンパイルし、参照機械語とELF、HEXの一致を検査する。
- [タイマ](../targets/dspic33ak512mps512/ssc_lab_irq.h) と [SPI DMA](../targets/dspic33ak512mps512/ssc_lab_dma.h)　CPU公称192 MHz、FP 96 MHz、SCCP1の周期レジスタ959、Timer1 12 MHz。SPI1は24 MHz、直接PDI 0x82、DMA0/1。クロック異常、割込み過走、指令期限切れを監視する。

## 測定条件と結果

XC-DSC 4.00でリンクした実際のELFを命令セットシミュレータで評価した。
100 kHzの予算は1,920サイクル。次表の単位はモデルサイクルで、割込み入口に8を加えた。
CPU時間は実機未測定。最悪実行時間の保証はない。

| 通信モード | 最適化 | ISRとDMA待ち | 割込み禁止区間とDMA待ち | 合計 | 余裕 | HEXのSHA-256先頭16桁 |
|---|---|---:|---:|---:|---:|---|
| Sync0 | O3 | 1,565 | 159 | **1,732** | **188** | `f1cb889449157cf9` |
| FreeRun | O3 | 1,565 | 145 | 1,718 | 202 | `0ee11543610de580` |
| Sync0 | O1 | 1,640 | 170 | 1,818 | 102 | `4e7d48940b5bee8c` |
| FreeRun | O1 | 1,640 | 161 | 1,809 | 111 | `6ab1babe1a1b0a1a` |

- 同じ4指令での従来試験ではO3が2,122から1,630に短縮。拡張試験ではSync0・O3が2,254から1,732に短縮した。40 kHzの4構成も同じ拡張試験で4,800サイクル以内。
- 拡張試験では非ゼロの電流・速度・残差を使うCSP、CSV、CSTを追加。SSC処理に加え指令更新、モード変更、期限切れ、無効化、片軸エラー、OP離脱、待機、新着なしの8経路を調べた。35バイトのSPI転送に対しRX35回とTX34回、占有1/2/4サイクル、開始64位相を走査。ISRと割込み禁止区間それぞれに独立した最大待ちを加えた。実バスの調停や全入力の上限は未確認。
- 8構成で旧版との状態比較112件が一致。1 ms連続時は100 kHzで電流100回、速度10回、位置4回。各構成で193ビットのクロック異常注入を確認。SSC入出力と時刻の一部にはスタブを使用した。
- 実SSCを使うホスト試験ではSync0を125 µsと62.5 µsで刺激し、各100 msで10,000回電流制御を実行。ピーク133バイトの通信と待ちのモデル値は52.084 µs。割込みとSPIが重なるため、両者の単純加算で通信周期を判定できない。実EtherCAT、TwinCAT OP、同期ジッタ、DMA競合は実機確認が必要。

## 手元での確認

Linux、Python 3.10以上、C11コンパイラを使用する。リポジトリ直下で実行する。

```sh
git submodule update --init --recursive
python3 -m unittest discover -s tests/ssc -v
```

この試験はSSCもmotorBenchも不要。全16,384角度と電流6条件で、汎用HALと最適化版の
d/q測定値、3相デューティを比較する。ここでは半ゲインの比例制御を使用する。

### 外部依存を使う8構成の再ビルド

[SSCとツールチェーンの設定](../README.md#test-the-stack-on-the-host) に従い、以下の入力をリポジトリの外に置く。
Pythonに `pyelftools`、ホストにASanとUBSanが必要。改行や生成済みソースを変更すると入力検査で停止する。

| 環境変数 | 指定するディレクトリ |
|---|---|
| `SSC_ROOT` | 正規のSSC 5.13の `src/` を含むルート |
| `XCDSC_ROOT` | MPLAB XC-DSC 4.00の `bin/` の親 |
| `DSPIC33AK_MP_DFP_ROOT` | dsPIC33AK-MP_DFP 1.6.273のPDSCと `xc16/` を含むルート |
| `MB250` | [motorBench 2.50.0](https://github.com/microchip-pic-avr-solutions/motorbench-release-collateral/tree/2.50.0) の `zsmt-reference-elra-lvmc.X` と `zsmt-reference-linix-lvmc.X` を含むルート |
| `MB256` | [motorBench 2.56.0](https://github.com/microchip-pic-avr-solutions/motorbench-release-collateral/tree/2.56.0) の `zsmt-reference-actblf02-mclv48v300w-33ak128.X` を含むルート |

```sh
python3 tools/shaft_irq.py --ssc-root "$SSC_ROOT" --motorbench "$MB250" --ak-pi "$MB256" --require-reviewed
python3 tools/shaft_irq.py --check-only --require-reviewed
```

別ディレクトリでの再ビルドでは8本すべてのHEXとELFのロードセグメントがバイト一致した。
シンボル表などが変化するため、ELFファイル全体のハッシュは再ビルド間で異なる。

成功時は `build/shaft-irq.json` に8本のELFとHEXのハッシュ、割込みベクタ、PIサイズ、ホストの結果が残る。
`--require-reviewed` は検証時の8本すべてとHEXが一致する場合だけ成功する。異なる場合は入力とツールの版を確認し、
この表のサイクル数を流用しない。ホストでは独立したPIの数式モデルを使う。
命令セットシミュレータは別環境で、このコマンドの確認範囲は再ビルド、イメージ照合とホスト試験まで。
SSC、MCAF、モータ定数の生成物、実験用バイナリは配布しない。
