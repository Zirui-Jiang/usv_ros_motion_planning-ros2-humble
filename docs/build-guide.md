# 编译手册

日期：2026-10-14。分支 `feature/wamv-berthing`，HEAD `abc636c`。

本文说明这个工作区怎样编译：有哪些包、标准命令每个参数的作用、改了什么文件要重建哪个包、怎样清理重来、LaDDS 构建脚本的边界，以及构建失败时怎么查。文中的耗时和失败案例都来自本机仓库 `log/` 目录里的 colcon 日志。

装 ROS、Gazebo 和依赖见[部署手册](deployment-guide.md)第 2 节。以下命令都在 Ubuntu 的 Bash 里、仓库根目录执行（本分支面向原生 Ubuntu 22.04；在 Windows 开发机上就是 WSL，下文的耗时数据也来自那台机器的 `/mnt/e`）。

## 1. 最短版本

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths src --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/setup.bash
```

记住三条：

1. `--base-paths src` 不能省。
2. 不要用 `--symlink-install`，也不要用 `scripts/build.sh`（原因见第 7 节）。
3. 安装区里放的是源码的**拷贝**。改了任何会被安装的文件（Python 代码、YAML、launch、world、URDF、C++），都要重建对应的包，仿真里才能看到变化。哪个文件对应哪个包见第 4 节。

## 2. 工作区组成

colcon 只从 `src/` 里找包，共 21 个。产物分别写到仓库根目录的 `build/`（中间文件）、`install/`（运行时加载的安装区）、`log/`（构建日志），三者都不进 Git，也不能从别的电脑拷过来。

| 类别 | 包 | 编译内容 | 依赖的本仓库包 |
| --- | --- | --- | --- |
| C++ 仿真与插件 | `sim_env` | C++ `fake_localization_node`；安装 launch、config、rviz、urdf、worlds、meshes、models | `common`、`usv_navigation`、`usv_perception`、`usv_decision`、`usv_control`、`usv_gazebo_plugins` |
| | `usv_gazebo_plugins` | 5 个 Gazebo 插件库：浮力、水动力、Otter 推力、WAM-V 推力、风 | `wave_gazebo_plugins` |
| | `wave_gazebo_plugins` | 4 个 Gazebo 插件库：水动力、波浪场、波浪显示、浪高计 | 无 |
| | `goal_set_plugin` | RViz 目标点工具（Qt5） | 无 |
| 感知 | `usv_perception` | C++ `costmap_support_node`（Nav2 代价地图生命周期）；Python 节点；安装 launch、config | `perception`、`usv_navigation`、`usv_navigation_interfaces` |
| 消息接口 | `usv_navigation_interfaces` | 模块间消息与服务的代码生成 | 无 |
| | `usv_mission_interfaces` | 任务服务的代码生成 | 无 |
| Python 节点包 | `usv_decision` | 决策节点；安装 launch、config | `common`、`path_planner`、`path_processor`、`trajectory_planner`、`usv_navigation`、`usv_navigation_interfaces` |
| | `usv_control` | 航控节点；安装 launch、config | `common`、`controller`、`usv_navigation`、`usv_navigation_interfaces` |
| | `usv_navigation` | 公共配置解析与节点基类；安装 `config/` 下全部 YAML（四份共享算法配置和各船型配置） | `common`、`controller`、`trajectory_planner`、`usv_navigation_interfaces` |
| | `usv_ladds_bridge` | LaDDS 桥（CMake 包，只装 Python 和配置） | `common`、`usv_navigation_interfaces` |
| | `usv_mission` | 保留的任务模块 | 多个 |
| Python 算法包 | `common`、`controller`、`path_planner`、`path_processor`、`trajectory_planner`、`perception` | 纯 Python，与 ROS 解耦 | 见各包 `package.xml` |
| 场景与资源 | `wave_gazebo`、`dynamic_xml_config`、`dynamic_rviz_config` | 只安装资源和脚本 | 无或 `wave_gazebo_plugins` |

构建顺序由 colcon 按依赖自动排，不用手动安排。

## 3. 标准命令逐项说明

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths src --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
```

| 部分 | 作用 |
| --- | --- |
| 只 `source /opt/ros/humble/setup.bash` | 在新终端里构建，不要预先加载基线安装区或别的工作区，否则 colcon 会把它们当作底层 |
| `--base-paths src` | `deliverables/` 下有旧导出包的副本（`common`、`controller`、`usv_decision` 等）。不限定范围时 colcon 会同时找到两份同名包，报 `Duplicate package names not supported` |
| `--executor sequential` | 一次只编一个包。本机所有构建记录都这样跑，并行执行器没有验证过 |
| `-DCMAKE_BUILD_TYPE=Release` | C++ 包按优化模式编译 |
| `-DBUILD_TESTING=ON` | 在本仓库里只影响两件事：`usv_gazebo_plugins`、`wave_gazebo_plugins`、`wave_gazebo`、`goal_set_plugin` 登记 `ament_lint_auto` 检查，`usv_ladds_bridge` 登记 pytest，二者都只在 `colcon test` 时用到。日常测试直接跑 pytest，不受它影响；`scripts/validation/build_clean.bash` 用的是 `OFF` |

装了 Conda 时先 `conda deactivate`，确保 `python3` 是系统的 `/usr/bin/python3`（3.10）。

构建成功的末尾是 `Summary: 21 packages finished`。之后每个要运行 ROS 的新终端都执行：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 pkg prefix usv_decision     # 应输出本仓库的 install/usv_decision
```

最后一行输出的路径如果是别的目录（比如基线安装区），说明这个终端加载的不是刚编好的安装区。

### 耗时参考

本机仓库在 `/mnt/e`（Windows 盘），WSL 有 6 核、约 10 GB 内存。日志里唯一一次 21 个包的全量构建（2026-09-21，Release，串行）共用时约 **22 分钟**：

| 包 | 用时 |
| --- | --- |
| `sim_env` | 313 秒 |
| `usv_gazebo_plugins` | 294 秒 |
| `wave_gazebo_plugins` | 227 秒 |
| `usv_perception` | 102 秒 |
| `usv_navigation_interfaces` | 54 秒 |
| 其余 16 个包 | 各 8–45 秒 |

日常只重建个别包时快得多：2026-10-12 至 10-13 的记录里，单个 Python 包 10–20 秒，`sim_env` 28–115 秒，`usv_navigation_interfaces` 67 秒。

内存紧张时，可以在命令前加 `MAKEFLAGS=-j2` 限制每个 C++ 包的并行编译数，`build_clean.bash` 就是这样设的。

## 4. 改了什么，重建什么

只重建部分包用 `--packages-select`。CMake 会沿用上次的缓存，所以不必每次重复 `--cmake-args`：

```bash
colcon build --base-paths src --packages-select usv_decision usv_control
```

| 改动的位置 | 要重建的包 |
| --- | --- |
| `src/core/shared/usv_navigation/config/**`（动力学、控制器、LOS、全局规划 YAML，含 `robots/<船型>/`） | `usv_navigation` |
| `src/core/shared/usv_navigation/usv_navigation/*.py` | `usv_navigation` |
| `src/core/perception_module/usv_perception/config/**`（建图、代价地图 YAML） | `usv_perception` |
| `usv_perception` 的 Python、launch 或 `src/costmap_support_node.cpp` | `usv_perception` |
| `usv_decision`、`usv_control` 的代码、launch、config | 各自的包 |
| 算法包 `common`、`controller`、`path_planner`、`path_processor`、`trajectory_planner`、`perception` 的代码 | 各自的包 |
| `src/sim_env/` 下的 launch、config、rviz、urdf、worlds、meshes、models，或 `src/fake_localization_node.cpp` | `sim_env` |
| `src/plugins/gazebo_plugins/usv_gazebo_plugins/src/*.cc`（推力、水动力等插件） | `usv_gazebo_plugins` |
| `src/plugins/gazebo_plugins/wave_gazebo_plugins/` | `--packages-above wave_gazebo_plugins`（它和依赖它的 `usv_gazebo_plugins`、`wave_gazebo`、`sim_env` 等） |
| `src/core/shared/usv_navigation_interfaces/` 下的 `.msg`、`.srv` | `--packages-above usv_navigation_interfaces`（接口包及所有依赖它的包） |
| `src/core/communication_module/usv_ladds_bridge/` | `usv_ladds_bridge` |
| `src/user_config/user_config.yaml` | 不用重建，启动时直接读源码 |
| `scripts/` 下的启动脚本、`scripts/validation/config/` 下的联调配置 | 不用重建，从源码目录运行 |
| 各包的 `test/`、`conftest.py`、`pytest.ini` | 不用重建，pytest 直接读源码 |

几点说明：

- **Python 改动同样要重建。** 安装方式是拷贝，不是链接。pytest 通过 `conftest.py` 读源码，所以会出现“测试通过了、仿真里却没变化”的情况，原因几乎都是忘了重建。
- **跨包引用的 Python 包只需重建被改的那个。** 比如改了 `common`，只重建 `common`；依赖它的包在运行时从安装区导入，不需要跟着重编。
- **改消息接口要把下游一起重建**，并且同时改决策、航控和 LaDDS 适配器（见 `CLAUDE.md`）。
- **`scripts/main.sh` 会改源码里的 world。** 它先按 `user_config.yaml` 生成障碍物，写回 `src/sim_env/worlds/<world>.world`，但启动读的仍是安装区里的旧文件，要再重建 `sim_env` 才会生效。这一步也会让 Git 里出现 world 文件的改动。
- 新增 YAML、launch 文件同样要重建，安装规则是构建时按目录收集的。
- `--packages-up-to <包>` 会把这个包和它依赖的所有包一起编，适合第一次只想跑通某个模块的时候。

## 5. 清理与全新构建

**清理单个包**：某个包的构建状态坏了（比如混用过 `--symlink-install`），删掉它的中间目录和安装目录再编：

```bash
rm -rf build/sim_env install/sim_env
colcon build --base-paths src --packages-select sim_env
```

**清理整个工作区**：先结束所有正在用这个安装区的仿真和节点，再删除三个产物目录，回到第 3 节重新全量构建。全量构建约 22 分钟。

```bash
rm -rf build install log
```

CMake 缓存里的选项不对时，也可以不删目录，加 `--cmake-clean-cache` 让 CMake 重新配置。

**按固定提交做一次干净构建**：`scripts/validation/build_clean.bash` 会把指定提交克隆到一个全新目录，在清空了继承环境的 shell 里构建（Release、`BUILD_TESTING=OFF`、`MAKEFLAGS=-j2`），然后检查安装产物、跑源码测试，并把过程记录到新目录的 `validation/` 下：

```bash
bash scripts/validation/build_clean.bash "$(pwd)" HEAD /home/usv/clean-build-001
```

它只构建已提交的内容，不带工作区里未提交的改动；新目录必须不存在，且不能在任何 Git 工作区里面。它在 WSL 里调用 `git`，在 Windows 侧创建的 worktree（如 `-colav` 目录）里会失败，只能对主仓库使用。

**多个 worktree**：每个 worktree 有自己的 `build/`、`install/`，各自全量构建一次，终端里只加载本目录的安装区，不要混用。

## 6. LaDDS 航路构建脚本

`scripts/build_ladds_route.bash` 是给 LaDDS 联调用的增量构建入口：

```bash
bash scripts/build_ladds_route.bash                              # 默认 10 个包
bash scripts/build_ladds_route.bash --packages usv_ladds_bridge  # 只编桥
```

它先加载基线安装区 `~/.local/share/usv_ros_motion_planning/base/install`，再用 `--allow-overriding` 把以下 10 个包编进仓库自己的 `install/`：`common`、`controller`、`path_planner`、`path_processor`、`trajectory_planner`、`usv_navigation_interfaces`、`usv_navigation`、`usv_decision`、`usv_control`、`usv_ladds_bridge`。

需要注意的边界：

- **不含** `usv_perception`、`sim_env` 和各插件包。改了这些，要用第 3、4 节的 `colcon build`。
- 基线安装区只存在于本机。其他电脑上没有它时，脚本不加载基线，直接在 `/opt/ros` 上构建这 10 个包，所以那边必须先做一次全量构建。也可以用 `--base-install <目录>` 或环境变量 `LADDS_BASE_INSTALL` 指定基线，见[部署手册](deployment-guide.md) 7.3。
- 构建完成后，运行 LaDDS 启动脚本的终端里不要再预先 `source install/setup.bash`。启动脚本自己按“基线 → 仓库”的顺序加载；如果终端已经加载过仓库安装区，基线反而会排到前面，节点会跑成基线里的旧版本。

## 7. 为什么不用 `--symlink-install` 和 `scripts/build.sh`

本仓库的安装区一直是拷贝安装。在已有的拷贝安装上改用 `--symlink-install`，Python 包那一步会失败：

```text
failed to create symbolic link '.../build/sim_env/ament_cmake_python/sim_env/sim_env'
because existing path cannot be removed: Is a directory
```

本机 `log/` 里 2026-09-22 到 09-23 的失败构建全部是这个原因，涉及 `usv_ladds_bridge`、`usv_perception`、`sim_env` 三个包。遇到时按第 5 节删掉该包的 `build/<包>`、`install/<包>`，再用不带 `--symlink-install` 的命令重编。

`scripts/build.sh` 用的正是 `--symlink-install`，而且没有 `--base-paths src`，会同时撞上第 3 节的重复包问题，所以不要用它构建本工作区。它唯一额外的功能是汇总 C++ 编译数据库，替代做法见第 8 节。

## 8. C++ 开发与编辑器

C++ 代码在 `sim_env`、`usv_perception`、`usv_gazebo_plugins`、`wave_gazebo_plugins`、`goal_set_plugin` 五个包里，按 C++17 编译，格式遵循根目录 `.clang-format`。

`rmp.code-workspace` 里的 clangd 读取 `build/compile_commands.json`。需要时在构建命令里加 `-DCMAKE_EXPORT_COMPILE_COMMANDS=ON`，各包会在 `build/<包>/` 下生成自己的编译数据库，再把它们合成一个：

```bash
colcon build --base-paths src --executor sequential --packages-select usv_gazebo_plugins \
  --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
python3 - <<'PY'
import glob, json
entries = []
for path in sorted(glob.glob("build/*/compile_commands.json")):
    with open(path) as handle:
        entries.extend(json.load(handle))
with open("build/compile_commands.json", "w") as handle:
    json.dump(entries, handle, indent=2)
print(len(entries), "entries")
PY
```

这段合并代码取自 `scripts/build.sh`，单独拿出来用的方式本机没有跑过。

## 9. 构建失败时怎么查

colcon 在终端只打印摘要。完整输出在 `log/latest_build/<包>/stdout_stderr.log`；也可以加 `--event-handlers console_direct+`，让编译输出直接显示在终端上。`log/latest_build` 是 Linux 符号链接，从 Windows 侧打不开，要在 WSL 里看，或者直接进带时间戳的 `log/build_<日期时间>/` 目录。

| 现象 | 原因与处理 |
| --- | --- |
| `Duplicate package names not supported` | 漏了 `--base-paths src` |
| `failed to create symbolic link ... Is a directory` | 混用了 `--symlink-install`，见第 7 节 |
| CMake 报找不到 `gazebo_dev`、`nav2_costmap_2d`、`ament_lint_auto` 等 | 依赖没装全。按部署手册 2.2 安装，或执行 `rosdep install --from-paths src --ignore-src --rosdistro humble -r -y` |
| 编译 Gazebo 插件时进程被杀、WSL 卡死 | 常见原因是内存不够（本机没遇到过），加 `MAKEFLAGS=-j2` 重试 |
| 构建成功，但运行的还是旧行为 | 没重建对应的包（见第 4 节），或终端加载的不是本仓库安装区（用 `ros2 pkg prefix` 确认） |
| bash 报 `$'\r': command not found` | 脚本被转成了 CRLF 换行，见部署手册第 8 节 |
| 构建时有 Python 报错，涉及 Conda 路径 | `conda deactivate` 后在新终端重编 |

## 10. 构建后自检

- [ ] 末尾显示 `Summary: N packages finished`，没有 `failed`
- [ ] 新终端加载安装区后，`ros2 pkg prefix usv_decision` 指向本仓库的 `install/`
- [ ] 纯算法测试通过：`python3 -m pytest src/core/decision_module/path_planner/test/test_grid_planning.py -q`
- [ ] 需要时跑全量回归（部署手册 5.3）或启动一次无界面仿真（部署手册 5.2）
