# 掌上动力学

本目录保留 iPhone 与 iPad 横屏应用 0.3（构建 5），以及较早的独立引擎测试工具 0.2。网页编辑器与桌面版共用 [vehicle_modeling_web](../vehicle_modeling_web) 的源码。在 `ios` 工作树构建，只会读取该工作树中的前端。网页 Agent 的开发目录可以继续保有自己的未提交修改。

## 使用本地工程

- [掌上动力学 Xcode 工程](ORVDModeling.xcodeproj) 启动后打开 GZ18。点击文件夹可选择本地工程或内置示例。工程保存在应用的 Documents/Projects，结果保存在 Library/Caches/SimulationResults，系统可能清理缓存。
- [ORVD 引擎测试](EngineLab/ORVDEngineLab.xcodeproj) 使用独立的应用标识，方便对照求解和计时。
- [曲柄滑块工程](examples/slider_crank/README.md) 是可以单独导入的示例，保留了 iPad 验证过的原始格式。它没有注册进主库或内置起点列表。

## 从干净的工作树构建

在 Apple silicon Mac 上使用 Xcode、Node.js 和 npm。已在 Xcode 27.3、Node 25.8.1 上验证，应用最低系统为 iOS 或 iPadOS 26。以下命令在仓库根目录运行。

已有匹配的引擎和模型库时，将包含 ORVDEngine.xcframework、ORVDData 的目录传给准备脚本。之前的 original-ios26/EngineLab 可以直接使用。

```sh
apps/vehicle_modeling_ios/scripts/prepare.sh /path/to/EngineLab
open apps/vehicle_modeling_ios/ORVDModeling.xcodeproj
```

首次构建也可从原来的 ORVD-Embedded.zip 重建。另需 CMake、Ninja 和已备好的四个依赖归档，分别为 Eigen 3.4.0、fmt 9.1.0、nlohmann/json 3.12.0 和 SUNDIALS 7.7.0。输出目录需为新目录，脚本只调整解包副本的最低系统版本。

```sh
mkdir -p build/ios
JOBS=10 apps/vehicle_modeling_ios/scripts/build_engine.sh \
  /path/to/ORVD-Embedded.zip /path/to/dependency-archives build/ios/embedded
apps/vehicle_modeling_ios/scripts/prepare.sh build/ios/embedded/kit
```

准备脚本会复制同一版本的静态库和模型数据，生成图标，执行 TypeScript 类型检查，构建离线页面。后续修改前端、样式或图标时，重新运行 `apps/vehicle_modeling_ios/scripts/prepare.sh` 即可。更换引擎前请先移走旧的 ORVDEngine.xcframework 和 ORVDData，以免混用不同版本。原始压缩包和依赖归档需另行保存。

两个目标使用自动签名。若要在新 Mac 上使用自己的团队，可在本目录的 LocalSigning.xcconfig 中填写 `DEVELOPMENT_TEAM = 你的团队标识`。此文件只保存在本机。Apple 开发者账号在 Xcode 内管理。

## 验证

```sh
npm --prefix apps/vehicle_modeling_web test
xcodebuild -project apps/vehicle_modeling_ios/ORVDModeling.xcodeproj \
  -scheme ORVDModeling -configuration Release -destination 'generic/platform=iOS' \
  -derivedDataPath build/ios/Modeling CODE_SIGNING_ALLOWED=NO build
```

给掌上动力学添加启动参数 `--check-modeling` 可在独立临时目录里测试 GZ18 的建模、修改、撤销、保存重开、运行、回放和曲线。结果写入应用的 Library/Caches/ModelingChecks.json。移除参数再启动即可使用正常工程目录。验证目录中的 CatalogueChecks.js 是同一入口下的替代检查脚本，用于覆盖 14 个起点和三车求解。TimingChecks.swift 配合引擎测试工具的 ORVDSession.swift 独立编译。

## 版本边界

- 现阶段 C++ 内核由单独的 ORVD-Embedded 发行包提供。该包使用按种类分开的力元数组，当前桌面库使用统一的 `force_elements`。应用打包时沿用同一发行包的引擎和资源。
- 本地页面通过 [modeling_transport.ts](../vehicle_modeling_web/src/service/modeling_transport.ts) 调用 Swift。命令编号、版本、错误和撤销状态保留在原协议里。桌面版继续使用 HTTP。
- 计算任务使用冻结工程和独立句柄。总耗时覆盖创建快照、求解、结果发布和清理。原生求解中途取消、后台续算、跨设备导入导出仍未接入。
