# CAT_BSP 开发文档

CAT_BSP 是面向 RoboMaster、轮腿机器人和工业高动态运动控制的 STM32H7 开源框架。参考板是达妙 DM-MC02，主控为 STM32H723VGT6。总线收发、板载传感器、健康监控与 RTOS 任务已有各自的入口；整车控制策略由应用接入。

## 从你的工作开始

| 你准备做什么 | 建议的阅读顺序 |
| --- | --- |
| 在电脑上练习排查电机掉线 | [运行本机 CLI](modules/system_and_apps.md#在本机演示-cli)，从事件时间[定位故障快照](modules/system_and_apps.md#跟着一次掉线读快照)。 |
| 给任务加功能 | 从[八个任务入口](modules/system_and_apps.md#八个线程如何交接工作)选择接入位置，再核对[任务优先级和栈](architecture/memory_dma_rtos.md)。 |
| USB 查询与故障回放 | 打开 CDC1，输入 `motor list`、`health`、`event fault previous`。[终端操作与示例](modules/system_and_apps.md#用-usb-终端查电机与故障) |
| 首次编译工程 | 先按[构建与移植指南](guides/getting_started_and_porting.md)得到 ELF，再读[系统总览](architecture/overview.md)，跟着启动函数找到第一个任务。 |
| 接入电机、传感器与整车控制 | 从[系统总览](architecture/overview.md)了解线程分工，再查[内存与调度](architecture/memory_dma_rtos.md)放置缓冲区，按[器件参考](modules/devices.md)绑定设备，最后在[任务接入契约](modules/system_and_apps.md)中确认运动许可。 |
| 选择控制器或滤波器 | 在[算法目录](modules/algorithms.md)查输入、输出与失败约定，然后用[系统服务与应用](modules/system_and_apps.md)确定在哪个任务中运行。 |
| 迁移主控或审查板级差异 | 先核对[内存与 DMA](architecture/memory_dma_rtos.md)，再读[总线参考](modules/bsp.md)，最后逐项完成[移植清单](guides/getting_started_and_porting.md)。 |

## 文档索引

| 文档 | 可以查到什么 |
| --- | --- |
| [系统分层与启动](architecture/overview.md) | 上电后何时开放中断回调，何时创建任务，哪些模块直接包含了其他层的头文件。 |
| [内存、DMA 与实时调度](architecture/memory_dma_rtos.md) | 链接器分区、缓存属性、堆的来源、静态占用、任务栈和中断优先级。 |
| [BB02 波形、快照与事件协议](architecture/blackbox_bb02.md) | 分区与运行编号、变长帧、独立快照、EV02 记录及测试向量。 |
| [板级总线](modules/bsp.md) | 六种总线或外设接口的收发入口、缓冲区与回调所有权，以及故障恢复条件。 |
| [板载与外接器件](modules/devices.md) | BMI088 标定和安装方向、Flash、电源、声光、按键、电机反馈和上位机通信。 |
| [算法参考](modules/algorithms.md) | 30 个实际模块的头文件、公开接口、数值条件和八个调用示例。 |
| [系统服务、应用与任务](modules/system_and_apps.md) | 如何读取一致的健康快照、判断运动许可、调用功率限制与坐标转换，哪些任务仍需应用接手。 |
| [构建、开发与移植](guides/getting_started_and_porting.md) | Ubuntu 和 Windows 的构建命令、CubeMX 版本约束、台架接入示例和移植核对项。 |

## 架构图集

| 入口 | 阅读方法 |
| --- | --- |
| [交互式架构浏览器](../Assets/Architecture/CAT_BSP_Architecture.html) | 下载后用浏览器打开即可离线查图。输入模块、头文件或公开类名，选中节点即可分别看到它引用谁、谁引用它。 |
| [源码分层与模块依赖](../Assets/Architecture/01_layered_module_dependency.svg) | 按层定位模块，按箭头方向读包含方与头文件归属方，边数对同一有向模块对去重。 |
| [中断与 RTOS 任务](../Assets/Architecture/02_rtos_isr_dataflow.svg) | 对照外设优先级、跨上下文传递数据的方式和八个线程的栈预算。 |
| [内存布局与 DMA 边界](../Assets/Architecture/03_h7_memory_dma_map.svg) | 按地址找到内存区域，再查 DMA 可达性、堆的两段分配和 Release 静态占用。 |
| [算法分类与实现形态](../Assets/Architecture/04_algorithm_catalog_map.svg) | 从四个功能组找到头文件，查看算法直接依赖的数学组件。 |
| [机器可读的源码清单](../Assets/Architecture/architecture_manifest.json) | 可逐条追溯依赖到包含方文件和行号，也可核对每个内存区域的占用依据。 |

源码或链接布局变化后，先构建 Debug 和 Release，再在仓库根目录依次执行以下命令。图集记录最近一次修改其固件输入的提交，两份静态占用取自本地链接映射。运行时栈余量、外设波形和断线恢复效果要在目标板上测量。

```bash
python3 docs/scripts/generate_architecture_diagrams.py
python3 docs/scripts/verify_docs.py
```

只验证已有图集时，直接运行第二条命令即可。校验在内存中重算并对比文件。本地缺少某个配置的 map 时，只核对随仓库发布的该份静态占用记录；重新构建对应固件后可逐项对账。

`verify_docs.py` 还会按 [C with Classes 约定](../README.md#开发约定)扫描 `User_File/` 自有固件以及中英文 README 和本手册中的 C/C++ 示例。它检查常见禁用语法和固件头文件保护宏，跳过主机测试、生成代码和第三方库。该检查基于文本匹配，修改接口后仍需编译验证。

接入文档站时可从 [MkDocs 导航片段](mkdocs_nav_snippet.yml) 选取导航，并保留图集和源码链接所需的相对位置。


### 接入 MkDocs 时保留资源位置

这些源码链接以仓库目录为基准。独立发布时，可将站点内容放在同一发布前缀的 `docs/` 下，并在同级提供 `Assets/Architecture/` 和链接使用的源码目录、仓库根文件。采用 `use_directory_urls: false` 时，模块页生成在原目录内，其相对资源链接可以沿用。仅复制 `docs/` 会丢失图集、原始头文件和电机说明。

并入已有站点时，将导航条目加到该站点的现有 `nav` 下，按导入后的目录添加前缀。若该站点使用目录式页面地址，可在导入时将跨目录源码链接指向对应版本的仓库页面，将图集链接改为站内静态资源地址。发布预览中分别从首页和一份模块页打开 SVG、离线 HTML 与源码链接，即可检验两种嵌套深度。
