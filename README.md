# XSAISubSys

`XSAISubSys` packages the core-independent XSAI accelerator subsystem into three strictly layered components so CPU cores (such as Rocket-Chip or XiangShan) instantiate only the generic `DecoupledUnit` inside the core/tile and attach the accelerator subsystem at the top level.

## Three-Layer Architecture

1. **Layer 1 — Generic Decoupled Unit (`xsai.du`, `XsaiDuCoreModule`)**
   - Pure Chisel with **zero dependency on AMU ISA, CUTE, DiffTest, L2, or any CPU core**.
   - Provides `DecoupledUnit[T <: Data]`, `PreCommitQueue[T <: Data]`, `SingleAddrUTlb`, `TranslationIO`, `AccelFeedbackIO`, `DuAccelPortIO[T]`, `Retirement`, `ExecReq`, `ExecResp`, `ExtCsrIO`, and the 6-action dispatch protocol (`DuActionKind` / `DuDispatch[T]`: `complete`, `enqueue`, `translateAndEnqueue`, `resetSync`, `acquire`, `fence`).
   - Lives inside the CPU core/tile behind a generic core plugin and exposes a single `DuAccelPortIO[T]` to the system top level.

2. **Layer 2 — AMU Matrix ISA & Frontend (`src/main/scala/amu`, `xsai.amu`, `XsaiAmuModule`)**
   - Built on top of `XsaiDuCoreModule` + `difftest` with **zero dependency on CUTE**.
   - Provides AMU opcode constants (`AmuOp`), matrix CSR addresses (`AmuCSRs`), instruction decode table (`AmuEncodings`), field views (`AmuRawInstFields`, `AmuImmView`), `AmuFrontend` (attached to `DecoupledUnit` via `DuAccelPortIO`, owns AMU architectural registers, CSR mirroring, type/shape legality validation, `MatrixCommand` packing, and AMU DiffTest probes), `MatrixCommand`, `MatrixLinkIO`, `MatrixIsaCaps`, and `AmuParams`.

3. **Layer 3 — CUTE Backend & Top-Level Assembly (`src/main/scala/cute`, `src/main/scala/top`, `XsaiCuteModule`)**
   - `cute/CuteAdapter.scala` (`xsai.backend.cute`): internal CUTE backend adapter translating `MatrixCommand` / `AccelFeedbackIO` to `cute.CUTEV2Top` and `cute.Cute2TL`, exposing TileLink master nodes and `matrixDataIn` ports, and attaching CUTE DiffTest probes (`DiffAmuCtrlEvent`, `DiffMatrixStoreEvent`).
   - `top/CuteMatrixSubSys.scala` (`xsai.top`): public top-level assembly combining `CuteSubSysParams` (including `isaCapsFromCute` and parameter builders), `CuteMatrixSubSys` (`AmuFrontend` + `CuteAdapter` + `CUTEV2Top` wired directly to `DecoupledUnit.io.accel` and L2), and `CuteMatrixSubSys.connectMatrixData`.
   - `dependencies/CUTE`: the `OpenXiangShan/CUTE` matrix engine (including `cute-fpe`) pinned as a Git submodule.

## Submodule Initialization

Only `dependencies/CUTE` is required when using Layer 3 (`XsaiCuteModule`); do not recursively initialize CUTE's standalone `rocket-chip` / `utility` / `XSAICache` submodules:

```sh
git submodule update --init dependencies/CUTE
```

Host projects using only Layer 1 (`XsaiDuCoreModule`) or Layer 2 (`XsaiAmuModule`) do not need to initialize or compile `dependencies/CUTE`.

## Mill Integration

`common.sc` exposes all three layered traits so the Scala compiler enforces the dependency boundaries:

```scala
import $file.dependencies.XSAISubSys.common

object xsaiDuCore extends $file.dependencies.XSAISubSys.common.XsaiDuCoreModule with HasChisel {
  def scalaVersion = T(v.scala)
  def chiselIvy = Some(v.chisel._1)
  def chiselPluginIvy = Some(v.chisel._2)
  override def millSourcePath = os.Path(sys.env("MILL_WORKSPACE_ROOT")) / "dependencies" / "XSAISubSys"
}

object xsaiAmu extends $file.dependencies.XSAISubSys.common.XsaiAmuModule with HasChisel {
  def scalaVersion = T(v.scala)
  def chiselIvy = Some(v.chisel._1)
  def chiselPluginIvy = Some(v.chisel._2)
  override def millSourcePath = os.Path(sys.env("MILL_WORKSPACE_ROOT")) / "dependencies" / "XSAISubSys"
  def duCoreModule = xsaiDuCore
  def difftestModule = difftest
}

object xsaiCute extends $file.dependencies.XSAISubSys.common.XsaiCuteModule with HasChisel {
  def scalaVersion = T(v.scala)
  def chiselIvy = Some(v.chisel._1)
  def chiselPluginIvy = Some(v.chisel._2)
  override def millSourcePath = os.Path(sys.env("MILL_WORKSPACE_ROOT")) / "dependencies" / "XSAISubSys"
  def amuModule = xsaiAmu
  def rocketModule = rocketchip
  def utilityModule = xsai
  def coupledL2Module = xsai
  def difftestModule = difftest
}
```
