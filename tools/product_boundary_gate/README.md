# tools/product_boundary_gate

开发期工具，不是交付物。`verify_product_boundary_gate.py` 检验产品边界闸门本身。闸门在两种情形下使配置失败：确认产品目标链接了 Drake，或者无法核实它的依赖，例如导入库的位置是无法求值的生成器表达式，或导入目标对检查不可见。

闸门是 [`cmake/OrvdProductBoundaryGate.cmake`](../../cmake/OrvdProductBoundaryGate.cmake)，在配置阶段检查目标图：产品模块目录及其子目录里定义的每个非导入目标，都不得链接 Drake。产品自带 Drake 的源码，但不链接 Drake。

## 运行

```text
python3 tools/product_boundary_gate/verify_product_boundary_gate.py [--cmake <cmake 可执行文件>]
```

`--cmake` 缺省为 `PATH` 上的 `cmake`。只用 Python 3 标准库。测试套件里它登记为 `verify_product_boundary_gate`。

## 输入与输出

脚本不读仓库里的构建目录。它在临时目录里逐个现造小的 CMake 工程，每个工程都包含仓库里的闸门模块本身，然后只做配置，不编译。
工程里的 Drake 目标是现造的：闸门读的是目标图，本机是否装有 Drake 与结果无关。

各情形分三类：

- **应当失败**：经由接口目标转手的链接、导入目标的库文件、各种写法的链接选项、裸的库文件路径、嵌套的产品目录、藏在生成器表达式后面的库文件。
- **应当通过**：干净的产品；产品目录之外的目标链接 Drake；只指明搜索目录或运行时路径的选项；名称里碰巧含有 drake 的无关目标。
- **应当拒绝判断**：产品目录里不是全局可见的导入目标。

全部情形符合预期时，在标准输出报告已验证的情形数。不符的情形逐条写到标准错误，附上那次配置的输出。

## 退出状态

| 状态 | 情形 |
|---|---|
| 0 | 全部情形符合预期 |
| 1 | 至少一个情形不符 |
| 2 | 找不到给定的 `cmake` |
