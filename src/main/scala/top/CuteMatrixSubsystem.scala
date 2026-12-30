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
import cute.{CUTEImplParameters, CuteDebugParams, CuteParams, CuteProfile, MatrixDataIO}
import freechips.rocketchip.tilelink.TLNode
import org.chipsalliance.cde.config.Parameters
import freechips.rocketchip.diplomacy.{LazyModule, LazyModuleImp}
import xscache.coupledL2.MatrixDataBundle
import xsai.amu.{AmuIsaUnit, AmuParams, AmuCommand}
import xsai.backend.cute.{CuteBackend, CuteCapabilityMap}
import xsai.du.{DuExtensionIO, DuParams, DuProtocolParams}

/** Physical dimensions come from the selected profile. ISA capacities follow the actual engine. */
case class CuteMatrixSubsystemParams(
  profile:        CuteProfile = CuteProfile.Default.copy(Tensor_MN = 128, Tensor_K = 64, MsyncRegs = 16),
  commandDepth:   Int = 16,
  enableDifftest: Boolean = true,
) {
  def toDuParams(
    commitWidth: Int,
    tagBits: Int,
    paBits: Int = 48,
    allowSameCycleCommit: Boolean = false,
    bypassMmu: Boolean = false,
  ): DuParams = DuParams(
    protocol = DuProtocolParams(commitWidth, tagBits, paBits,
      trackPc = enableDifftest || allowSameCycleCommit, allowSameCycleCommit = allowSameCycleCommit),
    commandDepth = commandDepth,
    numSyncRegs = profile.MsyncRegs,
    bypassMmu = bypassMmu,
  )

  def toCuteParams(
    l2Banks:              Int,
    debug:                CuteDebugParams = profile.Debug,
    enableMatrixPrefetch: Boolean         = false,
  ): CuteParams = CuteParams(
    profile              = profile.copy(Debug = debug),
    L2NBanks             = l2Banks,
    EnableDifftest       = enableDifftest,
    EnableMatrixPrefetch = enableMatrixPrefetch,
  )
}

/**
 * Complete top-level AMU + CUTE matrix accelerator subsystem.
 *
 * Connects directly to a core-side `DecoupledUnit` via `io.du` (`DuExtensionIO`)
 * and attaches to L2 via `tlNodes` and `io.matrixDataIn`.
 */
class CuteMatrixSubsystem(
  val subSysParams:  CuteMatrixSubsystemParams,
  val duParams:      DuParams,
  val csrWriteDirty: Boolean = false,
  val mcfgDelay:     Int     = 0,
  val msyncDelay:    Int     = 1,
  val amuCtrlDelay:  Int     = 1,
)(implicit p: Parameters)
    extends LazyModule
    with CUTEImplParameters {

  require(
    cuteParams.EnableDifftest == subSysParams.enableDifftest,
    s"CuteParams.EnableDifftest (${cuteParams.EnableDifftest}) must match CuteMatrixSubsystemParams.enableDifftest (${subSysParams.enableDifftest})",
  )

  require(duParams.numSyncRegs == cuteParams.profile.MsyncRegs)
  require(duParams.protocol.paBits <= 48, "CUTE accepts up to 48 physical address bits")
  require(cuteParams.Tensor_MN <= 511 && cuteParams.Tensor_K * 2 <= 511,
    "All tile dimensions, including packed 4-bit elements, must fit the 9-bit command fields")

  val amuParams = AmuParams(
    protocol       = duParams.protocol,
    numSyncRegs    = duParams.numSyncRegs,
    tlenb          = cuteParams.TrMatrixRegSize,
    trlenb         = cuteParams.Tensor_K,
    alenb          = cuteParams.AccMatrixRegSize,
    csrWriteDirty  = csrWriteDirty,
    enableDifftest = subSysParams.enableDifftest,
    mcfgDelay      = mcfgDelay,
    msyncDelay     = msyncDelay,
    isaCaps        = CuteCapabilityMap(cuteParams.profile.isa),
  )

  val backend = LazyModule(new CuteBackend(
    paBits         = duParams.protocol.paBits,
    includePc      = duParams.protocol.trackPc,
    amuCtrlDelay   = amuCtrlDelay,
    enableDifftest = subSysParams.enableDifftest,
  ))
  val tlNodes: Seq[TLNode] = backend.tlNodes

  lazy val module = new CuteMatrixSubsystemImp(this)
}

class CuteMatrixSubsystemImp(outer: CuteMatrixSubsystem)
    extends LazyModuleImp(outer)
    with CUTEImplParameters {

  private val q = outer.duParams.protocol

  val io = IO(new Bundle {
    val du           = Flipped(new DuExtensionIO(new AmuCommand(q.paBits), q))
    val matrixDataIn = Flipped(Vec(TrMatrixRegNBanks, Decoupled(new MatrixDataIO)))
  })

  private val isa     = Module(new AmuIsaUnit(outer.amuParams))
  private val backend = outer.backend.module

  isa.io.execution <> io.du.execution
  isa.io.csr       <> io.du.csr
  isa.io.trace     <> io.du.trace
  isa.io.hartId    := io.du.hartId
  backend.io.link         <> io.du.backend
  backend.io.hartId       := io.du.hartId
  backend.io.matrixDataIn <> io.matrixDataIn
}

object CuteMatrixSubsystem {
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
