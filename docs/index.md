---
title: ホーム
hide:
  - navigation
  - toc
---

<div class="ibis-hero" markdown>

<span class="ibis-hero__eyebrow">RoboCup Soccer Small Size League</span>

# ibis 公開ドキュメント

RoboCup SSL に出場するチーム ibis が、ロボット（Orion・Atlas）の仕様と、AI・ファームウェア・ツールの開発で得た知見を公開しています。

[仕様を読む :lucide-arrow-right:](specs/README.md){ .md-button .md-button--primary }
[チームHP](https://www.ibis-ssl.tokyo/){ .md-button }

</div>

<div class="ibis-lead" markdown>

個人情報以外の情報は基本的にこのサイトに蓄積しています。外部の方だけでなく自分たちのメモも兼ねているため、文脈を理解していないと分からない内容があるかもしれません。
その代わり情報量はかなりありますので、既に SSL に出場している方からこれから出場しようと思っている方まで、多くの方の助けになると思います。

</div>

## 仕様

Orion と Atlas、AI、トラッカーなどにまたがる共通仕様の正本です。[ibis-ssl/specs](https://github.com/ibis-ssl/specs) から生成しています。

<div class="grid cards" markdown>

-   :lucide-network:{ .lg .middle .ibis-icon } __共通仕様__

    ---

    システム構成、制御・設定・フィードバックパケット、停止判定、ファームウェア更新。

    [:lucide-arrow-right: システム構成へ](specs/common/system_overview.md)

    [:lucide-arrow-right: 仕様の目次へ](specs/README.md)

-   :lucide-circuit-board:{ .lg .middle .ibis-icon } __Orion__

    ---

    Main 基板の対外仕様、CM4 との UART、ブートローダー、CAN。

    [:lucide-arrow-right: Main 基板へ](specs/stm/orion_board_spec.md)

    [:lucide-arrow-right: CM4 との UART へ](specs/stm/orion_uart_cm4.md)

    [:lucide-arrow-right: CAN へ](specs/common/orion_can.md)

-   :lucide-car:{ .lg .middle .ibis-icon } __Atlas__

    ---

    4 輪ステアリング機体の責務と互換設計、SPI 通信、駆動状態、ファームウェア更新。

    [:lucide-arrow-right: 責務・互換設計へ](specs/common/atlas_can.md)

    [:lucide-arrow-right: SPI 通信へ](specs/common/atlas_spi.md)

    [:lucide-arrow-right: 駆動状態へ](specs/common/drive_status.md)

-   :lucide-monitor:{ .lg .middle .ibis-icon } __PC・連携__

    ---

    AI の crane、トラッカーの Duck、シミュレータとの接続。

    [:lucide-arrow-right: crane との連携へ](specs/pc/crane_integration.md)

    [:lucide-arrow-right: Duck との連携へ](specs/pc/duck_integration.md)

    [:lucide-arrow-right: シミュレーションへ](specs/pc/simulation.md)

</div>

## その他のリポジトリ

ibis-ssl の各リポジトリにある文書です。元のリポジトリから毎日取得しています。[一覧](others/index.md)

<div class="grid cards" markdown>

-   :lucide-bot:{ .lg .middle .ibis-icon } __robots__

    ---

    Orion と Atlas のファームウェア、機体上のソフトウェア、PC ツール。

    [:lucide-arrow-right: 構成とビルド](others/robots/doc/overview.md)

    [:lucide-arrow-right: セットアップ](others/robots/SETUP.md)

    [:lucide-arrow-right: SBC の全体構成](others/robots/doc/sbc_layers.md)

    [:lucide-arrow-right: PC ツール](others/robots/doc/host_tools.md)

-   :lucide-circuit-board:{ .lg .middle .ibis-icon } __Orion の基板__

    ---

    Main・BLDC・Sub・電源基板のファームウェアと、回路図・端子の資料。

    [:lucide-arrow-right: 基板資料](others/robots/orion/hardware/README.md)

    [:lucide-arrow-right: Main](others/robots/orion/main/doc/overview.md)

    [:lucide-arrow-right: BLDC](others/robots/orion/bldc/doc/overview.md)

    [:lucide-arrow-right: Sub](others/robots/orion/sub/doc/overview.md)

    [:lucide-arrow-right: 電源・キッカー](others/robots/orion/power/doc/overview.md)

-   :lucide-car:{ .lg .middle .ibis-icon } __Atlas の基板__

    ---

    Main・ステア・Sub・電源基板のファームウェアと、回路図・端子の資料。

    [:lucide-arrow-right: 基板資料](others/robots/atlas/hardware/README.md)

    [:lucide-arrow-right: Main](others/robots/atlas/main/doc/overview.md)

    [:lucide-arrow-right: ステア](others/robots/atlas/steer/doc/overview.md)

    [:lucide-arrow-right: Sub](others/robots/atlas/sub/README.md)

    [:lucide-arrow-right: 電源・キッカー](others/robots/atlas/power/doc/overview.md)

-   :lucide-compass:{ .lg .middle .ibis-icon } __crane__

    ---

    AI「Crane」のガイド、ROS 2 パッケージの解説、環境構築、開発ログ、他チーム調査。

    [:lucide-arrow-right: crane](others/crane/index.md)

-   :lucide-radar:{ .lg .middle .ibis-icon } __Duck__

    ---

    SSL-Vision の検出結果からボールとロボットを追跡するトラッカー。

    [:lucide-arrow-right: Duck](others/Duck/README.md)

    [:lucide-arrow-right: トラッカーの設計](others/Duck/Tracker/Design/Core/README.md)

-   :lucide-chart-scatter:{ .lg .middle .ibis-icon } __foxglove_crane_visualizer__

    ---

    Crane 用の Foxglove Studio 可視化拡張。

    [:lucide-arrow-right: foxglove_crane_visualizer](others/foxglove_crane_visualizer/README.md)

-   :lucide-box:{ .lg .middle .ibis-icon } __ハードウェア__

    ---

    基板の KiCad プロジェクトと機構の STEP。GitHub で公開しています。

    [:lucide-arrow-right: OrionHardware](https://github.com/ibis-ssl/OrionHardware)

    [:lucide-arrow-right: AtlasHardware](https://github.com/ibis-ssl/AtlasHardware)

</div>

ソースコードは [ibis-ssl の GitHub](https://github.com/ibis-ssl) で公開しています。
