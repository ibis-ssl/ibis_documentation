# その他のリポジトリ

[仕様](../specs/README.md)以外に、ibis-ssl の各リポジトリが持つドキュメントをここにまとめています。
各ディレクトリはビルド時に元のリポジトリから取得しているため、内容の修正は元のリポジトリで行ってください。

| ディレクトリ | 内容 | 元のリポジトリ |
|---|---|---|
| [robots](robots/README.md) | Orion と Atlas のファームウェア、機体上のソフトウェア、PC ツール、基板資料、作業ログ | [ibis-ssl/robots](https://github.com/ibis-ssl/robots) |
| [crane](crane/index.md) | AI「Crane」のガイド、パッケージ解説、開発ログ、他チーム調査 | [ibis-ssl/crane](https://github.com/ibis-ssl/crane) の `docs/` |
| [Duck](Duck/README.md) | ボールとロボットのトラッカーの使い方、設計、試験手順 | [ibis-ssl/Duck](https://github.com/ibis-ssl/Duck) |
| [foxglove_crane_visualizer](foxglove_crane_visualizer/README.md) | Crane 用の Foxglove Studio 可視化拡張 | [ibis-ssl/foxglove_crane_visualizer](https://github.com/ibis-ssl/foxglove_crane_visualizer) の `docs/` |
| [SwerveControllerF303](SwerveControllerF303/system.md) | 4 輪独立ステアロボットのステアリング制御基板（STM32F303） | [ibis-ssl/SwerveControllerF303](https://github.com/ibis-ssl/SwerveControllerF303) の `doc/` |

## ハードウェア

基板の KiCad プロジェクトと機構の STEP は GitHub で公開しています。

- [ibis-ssl/OrionHardware](https://github.com/ibis-ssl/OrionHardware)
- [ibis-ssl/AtlasHardware](https://github.com/ibis-ssl/AtlasHardware)

## robots に統一したリポジトリ

次のリポジトリの開発は 2026 年 12 月に [robots](robots/README.md) へ移りました。元のリポジトリはアーカイブ済みです。

| 元のリポジトリ | 移行先 |
|---|---|
| [Orion_CM4](https://github.com/ibis-ssl/Orion_CM4) | [全体構成](robots/doc/overview.md)（`cm4/`・`host/`・`shared/` など） |
| [G474_Orion_main](https://github.com/ibis-ssl/G474_Orion_main) | [orion/main](robots/orion/main/doc/overview.md) |
| [Orion_F303_BLDC](https://github.com/ibis-ssl/Orion_F303_BLDC) | [orion/bldc](robots/orion/bldc/doc/overview.md) |
| [Orion_F303_sub](https://github.com/ibis-ssl/Orion_F303_sub) | [orion/sub](robots/orion/sub/doc/overview.md) |
| [F303_boost](https://github.com/ibis-ssl/F303_boost) | [orion/power](robots/orion/power/doc/overview.md)、[atlas/power](robots/atlas/power/doc/overview.md) |
| [4WS_MainFW](https://github.com/ibis-ssl/4WS_MainFW) | [atlas/main](robots/atlas/main/doc/overview.md) |
