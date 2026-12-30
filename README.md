# XSAISubSys

The CPU tile contains a generic `DecoupledUnit` (DU). The system top attaches
`CuteMatrixSubsystem`, which instantiates `AmuIsaUnit` and the
CUTE backend. The CPU integration supplies instruction decode, retirement and
address translation.

## Hardware connections

```text
CPU tile                         CuteMatrixSubsystem
  DecoupledUnit
    execution (request / plan) <-> AmuIsaUnit
    csr                        <->   architectural state
    trace                       ->   DiffTest probes
    backend.committedCmd        -> CuteBackend -> CUTEV2Top <-> Cute2TL <-> L2
    backend.feedback            <-   release / backendBusy
```

`AmuIsaUnit` constructs an `AmuCommand` and returns a `DuExecPlan`. The DU
performs any required translation and queues the payload. `CommitOrderedQueue`
reserves output capacity at enqueue, discards redirected speculative entries
and attaches the optional retirement PC to each `CommittedCommand`. The backend
consumes this stream directly. An execution response alone does not authorize
backend issue.

| Instruction | DU action | Effect |
| --- | --- | --- |
| Configuration, initialization, exceptions | `complete` | Local result or immediate state update |
| Matrix memory | `translateAndEnqueue` | Translate the base address, then enqueue |
| Empty scale transfer | `enqueue` | Preserve ordering without translation |
| MMA, zero, release | `enqueue` | Execute after commit, release increments the DU counter |
| Sync reset | `resetSync` | Clear the DU counter |
| Acquire | `acquire` | Wait for the target counter value |
| Fence | `fence` | Wait for CPU stores, both queue stages and the backend to drain |

The host must issue immediate state changes non-speculatively and keep relevant
configuration stable during execution stalls. `allowSameCycleCommit` selects
the single-issue path with one speculative slot and a same-cycle commit bypass.
The commit tag must still match. The host MMU owns page walks and permission checks.

## Matrix address translation

The DU translates only the base address. The matrix must be physically
contiguous with compatible permissions across its footprint.

* `bypassMmu = true` uses the address directly, truncated to PA width.
* Otherwise, `extTlbEntries = 0` (DU default) delegates every translation to
  the host. Positive values enable the Extension TLB (ExtTLB, `paBits > 12`).

Return one registered response per accepted request, including cancellations
(`cancelled`). Only one request can be outstanding. Set `allowExtTlbRefill`
only for a linear, offset-preserving 4 KiB mapping with uniform permissions
for the requested access type.

Assert `translation.flush` before context or permission changes affect a hit.
Flush clears the ExtTLB and retries a live translation. `exec.abort` drops
the instruction. A command waiting for queue space retains its PA.

## Build dependencies and source layout

| Mill trait | Scala sources | Responsibilities |
| --- | --- | --- |
| `XsaiDuCoreModule` | `du/`, `mmu/` | DU protocol, execution, commit ordering and translation control |
| `XsaiAmuModule` | `amu/` | ISA definitions, command and capability types, `AmuIsaUnit` and DiffTest |
| `XsaiCuteModule` | `backend/cute/`, `top/`, CUTE | Profile mapping, native encoding, backend, L2 and top-level wiring |

Use one `CuteMatrixSubsystemParams` to build the tile's `DuParams` and the
system's `CuteParamsKey`. Pass that same `DuParams` to the subsystem.
The selected CUTE profile determines register capacity and supported MMA
triples. `Tensor_K` is in bytes. Unsupported triples raise an illegal instruction
before enqueue.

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
