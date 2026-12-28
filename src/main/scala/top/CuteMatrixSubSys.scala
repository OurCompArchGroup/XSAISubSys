/***************************************************************************************
* Copyright (c) 2024-2026 Beijing Institute of Open Source Chip (BOSC)
* Copyright (c) 2020-2026 Institute of Computing Technology, Chinese Academy of Sciences
*
* XiangShan is licensed under Mulan PSL v2.
* You can use this software according to the terms and conditions of the Mulan PSL v2.
* You may obtain a copy of Mulan PSL v2 at:
*          http://license.coscl.org.cn/MulanPSL2
*
* THIS SOFTWARE IS PROVIDED ON AN "AS IS" BASIS, WITHOUT WARRANTIES OF ANY KIND,
* EITHER EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO NON-INFRINGEMENT,
* MERCHANTABILITY OR FIT FOR A PARTICULAR PURPOSE.
*
* See the Mulan PSL v2 for more details.
***************************************************************************************/

package xsai.top

import chisel3._
import chisel3.util._
import cute.{CUTEImplParameters, CuteDebugParams, CuteParams, CuteProfile, MatrixDataIO, MatrixIsaParams}
import freechips.rocketchip.tilelink.TLNode
import org.chipsalliance.cde.config.Parameters
import org.chipsalliance.diplomacy.lazymodule._
import xscache.coupledL2.MatrixDataBundle
import xsai.amu.{AmuFrontend, AmuParams, MatrixCommand, MatrixIsaCaps}
import xsai.backend.cute.CuteAdapter
import xsai.du.{DuAccelPortIO, DuParams, QueueParams}

object CuteSubSysParams {
  /** Map CUTE's MatrixIsaParams into accelerator-agnostic AMU capabilities. */
  def isaCapsFromCute(isa: MatrixIsaParams): MatrixIsaCaps = {
    import cute.FpeOp._
    val formats = Seq(
      5  -> Nvfp4F32,
      6  -> Mxfp4F32,
      13 -> Mxint4F32,
      14 -> Mxfp8e5m2F32,
      15 -> Mxfp8e4m3F32,
    )
    MatrixIsaCaps(
      enableScalingFactor = isa.enableScalingFactor,
      supportedScaleTypes = formats.collect { case (code, op) if isa.fpeConfig.enabledOps(op) => code }.toSet,
    )
  }
}

/** Core-agnostic configuration for the CUTE-backed XSAI matrix subsystem (DU + AMU + CUTE). */
case class CuteSubSysParams(
  maxTileM:       Int     = 128,
  maxTileN:       Int     = 128,
  maxTileK:       Int     = 64,
  tlenb:          Int     = 8192,
  trlenb:         Int     = 64,
  alenb:          Int     = 65536,
  numSyncRegs:    Int     = 16,
  preCommitDepth: Int     = 16,
  enableDifftest: Boolean = true,
) {
  require(numSyncRegs > 0 && numSyncRegs <= 32)

  def tensorMN: Int = maxTileM.max(maxTileN)

  def toQueueParams(
    commitWidth:   Int,
    tagBits:       Int,
    paBits:        Int     = 48,
    retireOnIssue: Boolean = false,
  ): QueueParams = QueueParams(
    depth         = preCommitDepth,
    commitWidth   = commitWidth,
    tagBits       = tagBits,
    paBits        = paBits,
    debug         = enableDifftest,
    retireOnIssue = retireOnIssue,
  )

  def toDuParams(
    commitWidth:   Int,
    tagBits:       Int,
    paBits:        Int     = 48,
    retireOnIssue: Boolean = false,
    bare:          Boolean = false,
  ): DuParams = DuParams(
    queue       = toQueueParams(commitWidth, tagBits, paBits, retireOnIssue),
    numSyncRegs = numSyncRegs,
    bare        = bare,
  )

  def toAmuParams(
    queue:         QueueParams,
    csrWriteDirty: Boolean       = false,
    mcfgDelay:     Int           = 0,
    msyncDelay:    Int           = 1,
    isaCaps:       MatrixIsaCaps = MatrixIsaCaps(),
  ): AmuParams = AmuParams(
    queue         = queue,
    numSyncRegs   = numSyncRegs,
    tlenb         = tlenb,
    trlenb        = trlenb,
    alenb         = alenb,
    csrWriteDirty = csrWriteDirty,
    mcfgDelay     = mcfgDelay,
    msyncDelay    = msyncDelay,
    isaCaps       = isaCaps,
  )

  def toCuteParams(
    l2Banks:              Int,
    debug:                CuteDebugParams = CuteDebugParams.NoDebug,
    enableMatrixPrefetch: Boolean         = false,
  ): CuteParams = CuteParams(
    profile = CuteProfile.Default.copy(
      Tensor_MN = tensorMN,
      Tensor_K  = maxTileK,
      MsyncRegs = numSyncRegs,
      Debug     = debug,
    ),
    L2NBanks             = l2Banks,
    EnableDifftest       = enableDifftest,
    EnableMatrixPrefetch = enableMatrixPrefetch,
  )
}

/**
 * Complete top-level AMU + CUTE matrix accelerator subsystem.
 *
 * Connects directly to a core-side `DecoupledUnit` via `io.du` (`DuAccelPortIO`)
 * and attaches to L2 via `tlNodes` and `io.matrixDataIn`.
 */
class CuteMatrixSubSys(
  val subSysParams:  CuteSubSysParams,
  val queue:         QueueParams,
  val csrWriteDirty: Boolean = false,
  val mcfgDelay:     Int     = 0,
  val msyncDelay:    Int     = 1,
)(implicit p: Parameters)
    extends LazyModule
    with CUTEImplParameters {

  require(
    cuteParams.EnableDifftest == subSysParams.enableDifftest,
    s"CuteParams.EnableDifftest (${cuteParams.EnableDifftest}) must match CuteSubSysParams.enableDifftest (${subSysParams.enableDifftest})",
  )

  val amuParams: AmuParams = subSysParams.toAmuParams(
    queue         = queue,
    csrWriteDirty = csrWriteDirty,
    mcfgDelay     = mcfgDelay,
    msyncDelay    = msyncDelay,
    isaCaps       = CuteSubSysParams.isaCapsFromCute(cuteParams.profile.isa),
  )

  val adapter = LazyModule(new CuteAdapter(
    paBits         = queue.paBits,
    cmdDebug       = queue.trackPc,
    enableDifftest = subSysParams.enableDifftest,
  ))
  val tlNodes: Seq[TLNode] = adapter.tlNodes

  lazy val module = new CuteMatrixSubSysImp(this)
}

class CuteMatrixSubSysImp(outer: CuteMatrixSubSys)
    extends LazyModuleImp(outer)
    with CUTEImplParameters {

  private val q = outer.queue

  val io = IO(new Bundle {
    val du           = Flipped(new DuAccelPortIO(new MatrixCommand(q.paBits, false), q))
    val matrixDataIn = Flipped(Vec(TrMatrixRegNBanks, Decoupled(new MatrixDataIO)))
  })

  private val frontend = Module(new AmuFrontend(outer.amuParams))
  private val backend  = outer.adapter.module

  frontend.io.du          <> io.du
  backend.io.cmd          <> frontend.io.cmd
  frontend.io.feedback    <> backend.io.feedback
  backend.io.hartId       := io.du.hartId
  backend.io.matrixDataIn <> io.matrixDataIn
}

object CuteMatrixSubSys {
  /** Connect L2 bank matrix-data channels to CUTE's matrixDataIn ports.
    * Keep consecutive L2 banks together, giving the first ports any extra banks.
    */
  def connectMatrixData(
    banks: Seq[DecoupledIO[MatrixDataBundle]],
    ports: Seq[DecoupledIO[MatrixDataIO]],
  ): Unit = {
    require(ports.nonEmpty)
    val perPort = banks.size / ports.size
    val extra   = banks.size % ports.size
    def start(i: Int): Int = i * perPort + i.min(extra)

    for ((port, i) <- ports.zipWithIndex) {
      val group = banks.slice(start(i), start(i + 1))
      if (group.isEmpty) {
        port.valid := false.B
        port.bits  := DontCare
      } else {
        val source = if (group.size == 1) group.head else {
          val arb = Module(new Arbiter(chiselTypeOf(group.head.bits), group.size))
          arb.io.in.zip(group).foreach { case (in, bank) => in <> bank }
          arb.io.out
        }
        port.valid       := source.valid
        port.bits.data   := source.bits.data.data
        port.bits.source := source.bits.sourceId
        source.ready     := port.ready
      }
    }
  }
}
