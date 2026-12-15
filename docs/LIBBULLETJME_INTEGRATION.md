# Libbulletjme 集成

## 版本与制品

- Java wrapper：`com.github.stephengold:Libbulletjme-Windows64:23.2.0` 的主 JAR。不同平台主 JAR 的 Java 类相同；名称不代表运行时只能用于 Windows。
- Linux 原生：`Libbulletjme-Linux64:23.2.0:SpMtRelease`。
- Windows 原生：`Libbulletjme-Windows64:23.2.0:SpMtRelease`。

`SpMtRelease` 是线程安全构建。加载后还会用 `NativeLibrary.isThreadSafe()` 验证，避免误把单线程 native 放入每 Level 多线程环境。

## 构建布局

`extractLibbulletNatives` 将上游原生制品规范化到：

```text
natives/linux/x86_64/libbulletjme.so
natives/windows/x86_64/bulletjme.dll
```

`extractLibbulletClasses` 将 wrapper 类作为额外 main classes 输出目录。这样既能进入最终单体模组 JAR，也能被 ForgeGradle 开发环境的 ModLauncher transforming module 看见。仅把依赖声明为普通 `implementation` 会留在 bootstrap classpath，Mixin 变换时解析 `PhysicsTickListener` 仍可能失败。

## 运行时加载

`NativePhysicsLoader`：

1. 规范化 `os.name` 和 `os.arch`；
2. 仅接受 Windows/Linux 的 `amd64` 或 `x86_64`；
3. 从模组资源读取二进制并校验固定 SHA-256；
4. 释放到系统临时目录下的版本/哈希隔离目录；
5. 原子替换损坏或不完整的缓存文件；
6. 使用绝对路径 `System.load`；
7. 校验 native 版本 `23.2.0` 和线程安全标记。

当前哈希：

- Linux：`578b360d15c6e863f94f6744affaa37dc6f6f55b0eb1c75e5a35a85886a38a1d`
- Windows：`433d860e80c324c106570f5da76c2c15b43184a075074097bd6e21096147b27a`

替换上游版本时必须同时更新 wrapper、两平台 native、版本常量、哈希、JUnit 和 GameTest，不能只改 Maven 版本号。

## 发布边界

最终 Spark Core JAR 内嵌 wrapper 与 native；Kotlin for Forge 仍是正常 Forge 前置。第三方许可见根目录 `THIRD_PARTY_NOTICES.md`。

## 可选双精度多体构建（外部补丁集）

默认单精度构建直接使用上游官方 `SpMtRelease` 原生二进制。启用 `-Dspark.physics.articulation.level=true` 时加载的双精度 `natives/articulation/<platform>/x86_64/libbulletjme.*` 与 `libarticulation_api.*` 不修改上游仓库，而是通过外置补丁集在构建期生成：

- 上游版本锁定与文件 SHA-256 清单：`patches/libbulletjme/upstream.cmake`（Libbulletjme `23.2.0`，提交 `f06cb29c87745558de04482e716a4aff7238807d`）。
- 外部统一 diff 补丁：`patches/libbulletjme/0001..0005.patch`（`0001`–`0003` 为核心/R1 必需补丁，`0004`–`0005` 为历史 D7 专用，待 R1 验收进入 N6 后删除）。
- 构建期应用脚本：`patches/libbulletjme/apply_patches.cmake`（校验原文件 SHA-256 后复制到构建目录应用 `git apply`，上游源码目录严格只读）。
- 本地一键构建：`scripts/build-articulation-natives.sh`。
- 双平台（Linux + Windows）自动化构建与打包：`.github/workflows/articulation-natives.yml`。
