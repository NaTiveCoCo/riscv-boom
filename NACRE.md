# NACRE Modifications to SonicBOOM (`riscv-boom`)

本仓库基于上游 **SonicBOOM（BOOM v3）**（基线提交 `54f11b85`）扩展，为 **NACRE** 架构提供乱序超标量处理器微架构实现（在 Alveo U280 FireSim FPGA 上运行主评估配置 `NACCMediumBoom` 及 `NACC1b` 对照配置），归属于硬件 **TCB**。

> **架构分工**：BOOM v3 直接复用 `chipyard/generators/rocket-chip` 中的 `CSRFile`、`PTW` 与前端 `TLB`（ITLB）。因此本仓库的改动非常集中，主要聚焦于 BOOM v3 乱序 **LSU / NBDTLB**、译码连线以及配置参数。共享 CSR、PTW 与位图语义请配合阅读 [`rocket-chip/NACRE.md`](https://github.com/NaTiveCoCo/rocket-chip/blob/NACRE-porting/NACRE.md) 与主仓硬件规范 [NaTiveCoCo/nacc_boom](https://github.com/NaTiveCoCo/nacc_boom)（`specs/hardware/a-mode-privilege-model/hw_design.md`）。

---

## 1. 定位与改动概览

- **上游基线**：SonicBOOM（`54f11b85`）
- **改动规模**：共 **10 个文件**（`+604 / -61` 原始行），其中 75% 以上集中在 `src/main/scala/v3/lsu/tlb.scala`（`+454` 行）。
- **核心微架构扩展**：
  1. **BOOM `NBDTLB` `A`-Provenance 隔离与 Raw-Tag 判权**（`v3/lsu/tlb.scala`）：数据 TLB 表项记录 `A` provenance 并缓存 2-bit 物理页 raw tag，在世界切入 `AS` 时保留有效表项、按实时 `A`/特权级重新计算数据访问权限，消除世界切换时的全量 DTLB 刷洗。
  2. **字节级单向 `I/O Grant Window` 执行检查**（`v3/lsu/tlb.scala`、`v3/lsu/lsu.scala`）：在乱序 LSU / `NBDTLB` 访存路径中实时核对 `asgrantbase`/`asgrantend`/`asgrantcfg` 字节边界与方向，允许 `S` 域在单次 syscall 期间零拷贝访问被授权的 `AU` 私有字节区间，越界或反向访问立即触发访问异常。
  3. **大页 4 KiB 碎片失效与 Bare 访存策略**（`v3/lsu/tlb.scala`）：当大页（2 MiB / 1 GiB）重叠 bitmap target 区域时正确处理与失效全部 BOOM TLB 表项中的 4 KiB 碎片；放行有效 `AS` Bare 数据访存，拒绝 `AU` Bare 数据访存。
  4. **CS-PTW 受保护区旁路收紧**（`v3/lsu/tlb.scala`）：在提交 `0a906c65` 中将 BOOM DTLB 中 PTW 受保护物理区旁路严格限制为仅允许 `priv=M`，防止不可信 `S` 域通过伪造页表绕过保护区检查。
  5. **乱序核状态传递与可选 1-bit `M-Bitmap` 配置**（`v3/exu/{core,decode}.scala`、`v3/common/{parameters,config-mixins,tile}.scala`）：译码 `ASRET` 指令、隔离 PTW 请求与 fault replay、传递 hidden `A` / `MPRV+MPA` 有效数据特权，并提供两个 Chisel 配置片段：
     - **`WithNACCBoom`**（`useNACC = true`）：完整 2-bit NACRE BOOM v3；
     - **`WithNACC1bBoom`**（`useNACC1b = true`）：1-bit 硬件物理页位图对照基线（`M-Bitmap`）。

---

## 2. 修改文件清单（10 个）

| 文件 | 变更 | 说明 |
|---|---|---|
| `src/main/scala/v3/lsu/tlb.scala` | `+454` / `-` | `NBDTLB` 核心扩展：`A`-provenance 隔离、raw-tag 实时判权、`I/O Grant Window`、大页碎片失效、`useNACC1b` 与 CS-PTW M-only 旁路 |
| `src/main/scala/v3/common/parameters.scala` | `+83` / `-` | 新增 `useNACC` / `useNACC1b` 核参数定义 |
| `src/main/scala/v3/lsu/lsu.scala` | `+53` / `-` | LSU 传递 hidden `A` / 有效数据特权、PTW 请求隔离与 fault replay 修复 |
| `src/main/scala/v3/common/config-mixins.scala` | `+23` 行 | 新增 `WithNACCBoom` 与 `WithNACC1bBoom` 配置片段 |
| `src/main/scala/v3/exu/core.scala`, `decode.scala`, `common/tile.scala` | `+32` / `-` | `ASRET` 译码与 `AS` 状态信号在 BOOM v3 流水线及 Tile 层的连接 |
| `src/main/scala/v4/{common/tile,exu/core,lsu/tlb}.scala` | `+20` / `-` | 对接共享 `rocket-chip` 接口变动所需的 BOOM v4 最小编译兼容连线 |

---

## 3. 查看完整 Diff 与分支说明

```bash
# 查看相对上游 BOOM 的完整改动统计
git diff --stat 54f11b85..HEAD
```

- **`NACRE-porting`**（主开发分支）与 **`m-bitmap-1b`**：二者在硬件仓库中指向同一提交（通过 `WithNACCBoom` / `WithNACC1bBoom` 在编译期选择 2-bit NACRE 或 1-bit `M-Bitmap`）。
- **冻结 Tag**：`paper-submission-20261209`（含 CS-PTW 防护）、`pre-csptw-u280-baseline-20261206`（CS-PTW 合入前基线）。
