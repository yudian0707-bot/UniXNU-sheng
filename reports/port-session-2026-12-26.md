# sheng macOS 适配推进 · 2026-12-26 夜（Alma 独立推进，不动用户设备）

## 起点

- 读的线程：`my01ce1l893tbm1vi50`（小米平板刷 macOS · UniXNU），321 条，重点看 12-25 21:00 至 12-26 01:13 的收尾段。
- 12-25 的结论：huanmeng 内核 27.3.2 + 官方 UEFI（10.95 GiB 可用内存）+ NativeAdrenoMetalV2（12-22 版）+ `dpu-ubwc=2` 是当时能拿到的顶配；再优化属于硬件天花板。
- 01:13 用户让另一条线程把平板重启进 fastboot、准备刷官改 HyperOS；本线程负责继续推进 **macOS 适配**，并明确要求**不使用用户的平板**（不 adb / 不 fastboot / 不 SSH）。

## 做了什么

1. **工作区**：新建 `D:\本地项目\unixnu-port`（fork `yudian0707-bot/UniXNU-sheng` 的克隆），加 `upstream` = `UniXNU/UniXNU-sheng`。
2. **同步上游**：fork main 从 `57c1065`（v1.0.0）合并到上游最新 `2840883`，推送为 `3697d64`。
   v1.0.0 之后上游有 **26 个提交**，主要有：
   - 触摸唤醒恢复（`45f8e5e`/`a8baa50`）、`[touch state]` 诊断行（`12dbd4c`）
   - DisplayPort 链路保持、UCSI SET_UOR（`7034203`/`ac7a2c6`）
   - DPU 9.0 ABI v2 多层（`0e33453`）→ 因光标-only 黑屏回退到 `feat/dpu-multilayer`（`f2e5153`），main 保留单层
   - `configs/companion-pins.toml`：把 UniXNU / NativeMetal / uefi-sheng 钉到精确 SHA（`1aad162`）；
     uefi-sheng 固定为 `f8cd578`（含 mailbox 写入），**之前 lab 构建 `no boot entry found` 的根因（旧钉 `5ab39e04`）已在 CI 层修掉**
   - `aks-data-identity` 默认改为 1（`f2e5153`）：日常启动保留现有钥匙串 / Apple ID 登录，首次初始化仍用 2
3. **CI 构建**（fork 是 public 仓库，macOS arm64 runner）：

| run | 分支 | 参数 | 结果 |
| --- | --- | --- | --- |
| 51821130022 | main `3697d64` | `os=macos page_size=16k ram=all init_data=true` | **success**（约 33 分钟） |
| 51821400530 | `feat/dpu-multilayer` `8b78d73` | `os=macos 16k 12gb` | 失败：**排队 15 分钟没抢到 runner**（"not acquired by Runner"），不是代码失败 |
| 51821704310 | main（macos-lab，`root_storage=true`） | 完整安装集 | 我主动 cancel，让实验分支先排；需要时随时重跑 |

- seed：`data-seed-v3-ae5ce162888ee3eb-macos-16k` 缓存未命中（12-23 的缓存已过期），本次 `--init-data` 生成了新的 `data.dbr`
  （sha256 `c725c497…`，`data_volume_uuid` `6097AB9E-3546-461C-9AD9-1E5FC511F7DC`）。**seed 只影响全新安装**，boot 镜像本身不带 seed，
  所以这批 boot 镜像可以直接用于平板上现有安装的升级。

## 证据与草稿（都在 reports/）

- `macos27-cold-boot-usb-attached-2026-12-26.md`：插着 USB-C 冷启动/重启 → 无输出回 fastboot（`slot-successful:a=no`、retry 递减）；
  拔线再开机 → Mi logo → UniXNU 菜单 → macOS。`fastboot boot` 不受影响。与上游 #256 第 4 条（USB 接着时早期桌面 bring-up 易挂）互相印证。
- `draft-issue-185-comment.md`：给上游 #185（冷启动回 fastboot）的评论草稿，**未发布**，等用户点头。

## 产物（`D:\本地项目\unixnu-port\out\images-main\`）

| 文件 | 字节 | sha256 |
| --- | --- | --- |
| `images/boot/boot-12gb.img` | 71,127,040 | `abac106c…476dcd` |
| `images/boot/boot-8gb.img` = `boot.img` | 71,127,040 | `d93ff931…b7180` |
| `images/boot/boot-16gb.img` | 71,127,040 | `7f52cd48…7f392` |
| `images/payload/payload.img` | 268,435,456 | `4155f87e…c755f6ec` |
| `images/kernel/kernel.macho` | 149,127,168 | `ff927f38…d7cc1f` |
| `variants/boot-12gb-noals.img`（去 als=2） | 71,122,944 | `6380750a…0650a0921` |
| `installation-seed-macos-16k/data.dbr` | 20.9 MB | `c725c497…763b53` |

完整说明见 `out/images-main/README.md`（内核参数、组件 commit、用法、风险）。

- `boot-12gb.img` 已用 `unixnu-flash/verify/sheng_boot_repack.py --list` 复核：header v4，payload FAT sha256 与 `payload.img` 一致，
  菜单多了 `Initialize macOS Data and boot`（confirm_args 合并成 `data-reset=1 aks-data-identity=2`，上游 #309）。
- `boot-12gb-noals.img`：同一 payload 重新编码、参数去掉 `als=2`（#256 的 Wi-Fi 兜底），**未上机验证**。
- `feat/dpu-multilayer` 的 12 GB 实验镜像重跑中（run 51828766854）；本地有 `out/watch-multilayer.py` 在后台跟（每 2 分钟查一次，完成后写 `out/images-multilayer/STATUS.md` 并往本线程贴一条通知；100 分钟上限，自己退出）。

## 下一步

- 重跑 `feat/dpu-multilayer` 的 12 GB 测试镜像（runner 空出来时）。
- 对 `boot-12gb.img` 用 `verify/sheng_boot_repack.py --list` 核对内核参数；按需生成去 `als=2` 的 Wi-Fi 兜底变体。
- 需要完整重装集时再跑 `macos-lab`（`root_storage=true`）。
- 上游可做的下一步：#185 评论（有证据）、#277 回复实测桌面加载时间（暂无数据）、#297 多层诊断项。
