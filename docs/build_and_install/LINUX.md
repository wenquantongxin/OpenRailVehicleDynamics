# Linux／Ubuntu：源码构建与安装

本页给出 Ubuntu 24.04 x86-64 的构建与安装命令。共同依赖、归档下载和 CMake 平台机制见
[构建、安装与平台支持](README.md)。

## 支持边界

- GCC 13＋libgomp；
- Clang 20＋LLVM libomp；
- CMake 3.24 或更高版本；
- Ninja／Makefile generator；
- SIMPACK Realtime adapter 为 Linux 可选组件。

GCC 13.3.0＋libgomp、CMake 3.28.3、Ninja Release 构建与完整测试通过。

## 安装工具链

Ubuntu GCC 示例：

```sh
sudo apt update
sudo apt install git python3 cmake ninja-build gcc-13 g++-13
```

Clang 构建还需要同一主版本的 LLVM libomp：

```sh
sudo apt install clang-20 llvm-20-dev libomp-20-dev
```

不同 Ubuntu 版本的默认仓库未必同时提供这些主版本。Clang 20 可从发行版仓库或
[LLVM 官方 APT 仓库](https://apt.llvm.org/) 取得；无论来源如何，都必须保证 clang、头文件和
LLVM libomp 属于同一工具链，不与 GCC libgomp 混用。

检查版本：

```sh
cmake --version
ninja --version
gcc-13 --version
g++-13 --version
clang-20 --version
python3 --version
```

## 共同路径和离线 bundle

按 [共同归档与组包流程](README.md#获取固定依赖归档) 生成 bundle，然后设置：

```sh
export ORVD_SOURCE_ROOT=/absolute/path/OpenRailVehicleDynamics
export ORVD_WORK_ROOT=/absolute/path/orvd-work
export ORVD_BUNDLE_ROOT="$ORVD_WORK_ROOT/bundle"
```

GCC 与 Clang 必须各用自己的 dependency prefix、product build、test build 和 install prefix。

## GCC 13

### 完整离线超级构建

```sh
export ORVD_GCC_BUNDLE_BUILD="$ORVD_WORK_ROOT/linux-gcc13-bundle-build"
export ORVD_GCC_PREFIX="$ORVD_WORK_ROOT/linux-gcc13-prefix"

cmake -S "$ORVD_BUNDLE_ROOT" -B "$ORVD_GCC_BUNDLE_BUILD" -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_C_COMPILER=gcc-13 \
  -DCMAKE_CXX_COMPILER=g++-13 \
  -DCMAKE_INSTALL_PREFIX="$ORVD_GCC_PREFIX"

cmake --build "$ORVD_GCC_BUNDLE_BUILD"
```

### 当前源码完整测试

```sh
export ORVD_GCC_TEST_BUILD="$ORVD_WORK_ROOT/linux-gcc13-tests"
export ORVD_GCC_TEST_INSTALL="$ORVD_WORK_ROOT/linux-gcc13-test-install"

cmake -S "$ORVD_SOURCE_ROOT" -B "$ORVD_GCC_TEST_BUILD" -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_CXX_COMPILER=g++-13 \
  -DCMAKE_PREFIX_PATH="$ORVD_GCC_PREFIX" \
  -DCMAKE_INSTALL_PREFIX="$ORVD_GCC_TEST_INSTALL" \
  -DBUILD_TESTING=ON \
  -DORVD_BUILD_DRAKE_REFERENCE_TESTS=OFF

cmake --build "$ORVD_GCC_TEST_BUILD"

ctest --test-dir "$ORVD_GCC_TEST_BUILD" -N
OMP_NUM_THREADS=8 OMP_DYNAMIC=FALSE \
  ctest --test-dir "$ORVD_GCC_TEST_BUILD" \
        --output-on-failure -j1
```

以 `ctest -N` 获取实际注册清单，再执行全部测试并记录通过数量。额外查看真实 OpenMP 团队探针：

```sh
OMP_NUM_THREADS=8 OMP_DYNAMIC=FALSE \
  ctest --test-dir "$ORVD_GCC_TEST_BUILD" \
        -R '^verify_openmp_parallel_execution$' -V
```

输出必须表明 pragma 形成了真实多线程团队，而不是只成功链接 libgomp。

## Clang 20＋LLVM libomp

使用完全独立的目录：

```sh
export ORVD_CLANG_BUNDLE_BUILD="$ORVD_WORK_ROOT/linux-clang20-bundle-build"
export ORVD_CLANG_PREFIX="$ORVD_WORK_ROOT/linux-clang20-prefix"

cmake -S "$ORVD_BUNDLE_ROOT" -B "$ORVD_CLANG_BUNDLE_BUILD" -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_C_COMPILER=clang-20 \
  -DCMAKE_CXX_COMPILER=clang++-20 \
  -DCMAKE_INSTALL_PREFIX="$ORVD_CLANG_PREFIX"

cmake --build "$ORVD_CLANG_BUNDLE_BUILD"
```

如果 LLVM 安装在非系统默认 prefix，且已安装提供 `llvm-config-20` 的开发包，可把
`llvm-config-20 --prefix` 的结果作为外层
`CMAKE_PREFIX_PATH`；超级构建只把该提示传播给 ORVD 产品的 package discovery：

```sh
export ORVD_LLVM_PREFIX="$(llvm-config-20 --prefix)"
```

然后在配置命令中增加：

```text
-DCMAKE_PREFIX_PATH="$ORVD_LLVM_PREFIX"
```

当前源码测试：

```sh
export ORVD_CLANG_TEST_BUILD="$ORVD_WORK_ROOT/linux-clang20-tests"
export ORVD_CLANG_TEST_INSTALL="$ORVD_WORK_ROOT/linux-clang20-test-install"

cmake -S "$ORVD_SOURCE_ROOT" -B "$ORVD_CLANG_TEST_BUILD" -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_CXX_COMPILER=clang++-20 \
  -DCMAKE_PREFIX_PATH="$ORVD_CLANG_PREFIX" \
  -DCMAKE_INSTALL_PREFIX="$ORVD_CLANG_TEST_INSTALL" \
  -DBUILD_TESTING=ON \
  -DORVD_BUILD_DRAKE_REFERENCE_TESTS=OFF

cmake --build "$ORVD_CLANG_TEST_BUILD"

ctest --test-dir "$ORVD_CLANG_TEST_BUILD" -N
OMP_NUM_THREADS=8 OMP_DYNAMIC=FALSE \
  ctest --test-dir "$ORVD_CLANG_TEST_BUILD" \
        --output-on-failure -j1
```

如果 libomp 位于非默认 prefix，测试配置的 `CMAKE_PREFIX_PATH` 应同时包含 ORVD 依赖 prefix 和
LLVM prefix，例如：

```sh
"-DCMAKE_PREFIX_PATH=/path/to/linux-clang20-prefix;/path/to/llvm-20"
```

不要让 Clang 构建加载 libgomp，也不要让 GCC 构建加载 LLVM libomp。

## 安装与下游 consumer

超级构建已经把 ORVD 安装到工具链专属 prefix。源码直建可显式安装：

```sh
cmake --install "$ORVD_GCC_TEST_BUILD"
```

下游工程使用同一 ABI 工具链和 prefix：

```sh
cmake -S /absolute/path/to/consumer \
      -B /absolute/path/to/consumer-build -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_CXX_COMPILER=g++-13 \
  "-DCMAKE_PREFIX_PATH=$ORVD_GCC_TEST_INSTALL;$ORVD_GCC_PREFIX"
cmake --build /absolute/path/to/consumer-build
```

ORVD package config 会恢复 fmt、SUNDIALS、Eigen 和 OpenMP 的安装依赖。不要跨未经资格化的
compiler、C++ runtime 或 OpenMP runtime 复用静态 prefix。Clang 源码直建的 consumer 同样需要同时
提供 test-install 与 dependency prefix；若 LLVM libomp 使用非默认 prefix，再把
`$ORVD_LLVM_PREFIX` 追加为第三项。

## Linux 并行与性能资格

功能测试只固定 `OMP_NUM_THREADS` 和 `OMP_DYNAMIC`。正式性能实验还应冻结 placement、binding 和
active levels，例如：

```sh
taskset -c 0-11 \
env OMP_NUM_THREADS=12 \
    OMP_DYNAMIC=FALSE \
    OMP_PLACES=cores \
    OMP_PROC_BIND=spread \
    OMP_MAX_ACTIVE_LEVELS=1 \
./program
```

多 NUMA 节点机器可改用 `numactl --physcpubind=... --membind=...`。不要同时依赖未记录的 shell
环境；运行器记录启动时的 OpenMP 配置、接触 worker 请求数与可获得的 CPU affinity，
差分 Jacobian 的请求 worker 数由积分工作账本记录。这些是运行条件，不是线程使用率测量。

## 可选 SIMPACK Realtime 组件

该组件默认关闭，只在确有本机 SIMPACK 2021x Realtime SDK 时启用。专有 ABI 留在实现内部；
安装面提供高层 IRW 运行器和持有单个求解器实例的底层直调封装：

```sh
cmake -S "$ORVD_SOURCE_ROOT" -B /absolute/path/to/simpack-build -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_CXX_COMPILER=g++-13 \
  -DCMAKE_PREFIX_PATH="$ORVD_GCC_PREFIX" \
  -DCMAKE_INSTALL_PREFIX=/absolute/path/to/simpack-enabled-orvd \
  -DBUILD_TESTING=OFF \
  -DORVD_BUILD_SIMPACK_REALTIME_TOOLS=ON \
  -DORVD_SIMPACK_ROOT=/absolute/path/to/Simpack-2021x

cmake --build /absolute/path/to/simpack-build
cmake --install /absolute/path/to/simpack-build
```

下游工程显式请求该组件，并提供同一台机器上的 SIMPACK 安装根目录：

```cmake
set(OpenRailVehicleDynamics_SIMPACK_ROOT "/absolute/path/to/Simpack-2021x")
find_package(OpenRailVehicleDynamics CONFIG REQUIRED
             COMPONENTS simpack_realtime)
target_link_libraries(my_closed_loop PRIVATE ORVD::simpack_realtime)
```

需要自行安排控制交换时点的消费者可以链接同一组件中的
`ORVD::simpack_realtime_direct_call`，包含
`orvd/simpack_realtime/simpack_realtime_instance.h`。该封装提供具名输入／输出清单、
初始化输入、启动、保持输入和推进接口，并管理求解器实例的释放；交换时点与模型内部步长
由调用方和模型明确配置。高层运行器复用同一封装，其控制时序不变。

只有构建 ORVD 时启用了该组件、安装包包含对应目标、且消费端能找到 `spck_rt.h` 和
`linux64/libspck_rt.a` 时，请求才会成功。CMake 在非 Linux 宿主会直接拒绝构建选项。默认 ORVD
产品、安装包和默认测试集合不依赖 SIMPACK。

## 可选 CONTACT-rs 轮轨接触求解器

该组件默认关闭，只在本机已有 CONTACT-rs 的 C 接口安装时启用。它只在构建树中使用：不安装、不导出，
默认 ORVD 产品、安装包和默认测试集合不依赖 CONTACT-rs。

```sh
cmake -S "$ORVD_SOURCE_ROOT" -B /absolute/path/to/contact-rs-build -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_CXX_COMPILER=g++-13 \
  -DCMAKE_PREFIX_PATH="$ORVD_GCC_PREFIX" \
  -DORVD_BUILD_CONTACT_RS=ON \
  -DORVD_CONTACT_RS_ROOT=/absolute/path/to/contact-rs

cmake --build /absolute/path/to/contact-rs-build
```

`ORVD_CONTACT_RS_ROOT` 下须有 `include/contact_rs.h` 与 `lib/libcontact_rs_c.so`，缺少时配置以错误终止。
开关打开后另构建 `orvd_simulate_non_hertzian_contact` 及其测试；求解器与程序的用法见
[`tools/contact_rs`](../../tools/contact_rs/README.md) 与
[`apps/non_hertzian_contact_simulation`](../../apps/non_hertzian_contact_simulation/README.md)。

三件事各自独立：

- **ORVD 是否构建这一组件**，由上面两个变量决定。
- **所用的 CONTACT-rs 安装是否带 CUDA 设备**，由 CONTACT-rs 安装时决定，ORVD 的构建不检查也不区分。
  带设备的库在加载时需要 CUDA 的运行库。
- **是否登记在设备上求解的测试**，由 `-DORVD_TEST_CONTACT_RS_CUDA=ON` 决定，缺省关闭。它只登记
  测试，要求 `ORVD_CONTACT_RS_ROOT` 指向带 CUDA 设备的安装，并要求运行测试的机器有可用的 CUDA 设备。

一次运行是否在设备上求解，由交给程序的求解器设置文件决定，与以上构建选项无关。
