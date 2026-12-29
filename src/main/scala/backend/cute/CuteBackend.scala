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

package xsai.backend.cute

import chisel3._
import chisel3.util._
import cute.{CUTEImplParameters, CUTEV2Top, Cute2TL, CuteDifftest, MatrixDataIO, ZeroExt}
import cute.Bundles.{AmuArithIO, AmuCtrlIO => CuteAmuCtrlIO, AmuLsuIO, AmuMmaIO, AmuReleaseIO, MSew}
import difftest.{DiffAmuCtrlEvent, DiffMatrixStoreEvent, DifftestModule}
import freechips.rocketchip.tilelink.{TLIdentityNode, TLMessages, TLNode, TLWidthWidget}
import org.chipsalliance.cde.config.Parameters
import freechips.rocketchip.diplomacy.{LazyModule, LazyModuleImp}
import xscache.coupledL2.AmeIndexKey
import xsai.amu.{AmuCapabilities, AmuCommand, AmuElementType, AmuMmaType, AmuOp}
import xsai.du.DuBackendIO

/** Translate concrete CUTE operations into the AMU triples this backend can execute. */
object CuteCapabilityMap {
  import cute.FpeOp
  import FpeOp._

  private val scaled = Map(
    5 -> Nvfp4F32, 6 -> Mxfp4F32, 13 -> Mxint4F32, 14 -> Mxfp8e5m2F32, 15 -> Mxfp8e4m3F32,
  )
  private val triples = Map(
    AmuMmaType(0, 0, 4) -> I4I4I32, AmuMmaType(0, 1, 4) -> I4U4I32,
    AmuMmaType(1, 0, 4) -> U4I4I32, AmuMmaType(1, 1, 4) -> U4U4I32,
    AmuMmaType(2, 2, 4) -> I8I8I32, AmuMmaType(2, 3, 4) -> I8U8I32,
    AmuMmaType(3, 2, 4) -> U8I8I32, AmuMmaType(3, 3, 4) -> U8U8I32,
    AmuMmaType(7, 7, 12) -> Fp8e5m2F32, AmuMmaType(8, 8, 12) -> Fp8e4m3F32,
    AmuMmaType(9, 9, 12) -> F16F16F32, AmuMmaType(10, 10, 12) -> BF16BF16F32,
    AmuMmaType(11, 11, 12) -> TF32TF32F32,
  ) ++ scaled.map { case (tc, op) => AmuMmaType(tc, tc, 12) -> op }

  def apply(isa: cute.MatrixIsaParams): AmuCapabilities = {
    val enabled = isa.fpeConfig.enabledOps
    AmuCapabilities(triples.filter(x => enabled(x._2)).keySet, scaled.filter(x => enabled(x._2)).keySet)
  }

  def isScaled(tc: UInt): Bool = scaled.keys.toSeq.sorted.map(i => tc === i.U).reduce(_ || _)
}

/** CUTE engine, native command encoding, status, and TileLink bridge. */
class CuteBackend(
  val paBits: Int = 48,
  val includePc: Boolean = true,
  val enableDifftest: Boolean = true,
  val amuCtrlDelay: Int = 1,
)(implicit p: Parameters)
    extends LazyModule
    with CUTEImplParameters {

  val nativeBridge = LazyModule(new Cute2TL)
  val tlTapNodes: Seq[TLIdentityNode] = nativeBridge.node.map { chNode =>
    val widthWidget = TLWidthWidget(outsideDataWidthByte)
    val tapNode     = TLIdentityNode()
    tapNode := widthWidget := chNode
    tapNode
  }
  val tlNodes: Seq[TLNode] = tlTapNodes

  lazy val module = new CuteBackendImp(this)
}

class CuteBackendImp(outer: CuteBackend)
    extends LazyModuleImp(outer)
    with CUTEImplParameters {

  val io = IO(new Bundle {
    val link         = Flipped(new DuBackendIO(new AmuCommand(outer.paBits), outer.includePc))
    val matrixDataIn = Flipped(Vec(TrMatrixRegNBanks, Decoupled(new MatrixDataIO)))
    val hartId       = Input(UInt(8.W))
  })

  private val cuteTop = Module(new CUTEV2Top)

  outer.nativeBridge.module.io.mmu            <> cuteTop.io.mmu2llc
  outer.nativeBridge.module.io.matrix_data_in <> io.matrixDataIn
  private val tlBusy = !outer.nativeBridge.module.io.idle

  private def elementWidth(tc: UInt): UInt = {
    val widths = Map(4 -> MSew.e4, 8 -> MSew.e8, 16 -> MSew.e16, 32 -> MSew.e32)
    MuxLookup(tc, MSew.e8)(AmuElementType.widthBits.zipWithIndex.map {
      case (bits, code) => code.U -> widths(bits)
    })
  }

  // Native CUTE source or destination encoding, indexed by AMU type code.
  private val mmaEncodings = Vector(7, 3, 4, 0, 2, 0, 1, 0, 4, 1, 5, 6, 2, 2, 3, 4)
  private def mmaType(tc: UInt): UInt =
    MuxLookup(tc, 4.U(3.W))(mmaEncodings.zipWithIndex.map { case (bits, code) => code.U -> bits.U(3.W) })

  // ===========================================================================
  // Command Translation: AmuCommand -> cute.YGJKControl
  // ===========================================================================
  private val stream = io.link.committedCmd
  private val cmd    = stream.bits.cmd
  private val op     = cmd.op
  private val isMma  = op === AmuOp.mmacc.U
  private val isMem  = AmuOp.isMatrixMem(op)
  private val isRel  = op === AmuOp.mrelease.U
  private val isZero = op === AmuOp.mzero.U

  private val mmaPkg = WireInit(0.U.asTypeOf(new AmuMmaIO))
  private val tcS1   = cmd.mcfgS1(3, 0)
  private val tcS2   = cmd.mcfgS2(3, 0)
  private val tcD    = cmd.mcfg(3, 0)
  private val isFp   = tcD >= 5.U
  private val isBlockScaled = CuteCapabilityMap.isScaled(tcS1)
  mmaPkg.blockScaled := isBlockScaled
  mmaPkg.rm     := Mux(isFp, cmd.mcsr(10, 8), Cat(0.U(1.W), cmd.mcsr(1, 0)))
  mmaPkg.md     := cmd.md(3, 0)
  mmaPkg.sat    := cmd.mcsr(11)
  mmaPkg.ms1    := cmd.ms1(3, 0)
  mmaPkg.ms2    := cmd.ms2(3, 0)
  mmaPkg.mtilem := cmd.mtileM(8, 0)
  mmaPkg.mtilen := cmd.mtileN(8, 0)
  mmaPkg.mtilek := cmd.mtileK(8, 0)
  mmaPkg.types1 := mmaType(tcS1)
  mmaPkg.types2 := mmaType(tcS2)
  mmaPkg.typed  := mmaType(tcD)
  mmaPkg.isfp   := isFp

  private val lsuPkg       = WireInit(0.U.asTypeOf(new AmuLsuIO))
  private val isStore      = AmuOp.isMatrixStore(op)
  private val isScale      = AmuOp.isScaleMem(op)
  private val isTrans      = AmuOp.isMatrixTranspose(op)
  private val isWhole      = AmuOp.isWholeReg(op, cmd.ms2)
  private val isA          = AmuOp.isMatrixA(op)
  private val isB          = AmuOp.isMatrixB(op)
  private val isAcc        = AmuOp.isMatrixC(op)

  // A is M x K, B is K x N and the accumulator is M x N.
  // Scale transfers carry (register rows, K scale groups) for both A and B.
  private val rowsM         = cmd.mtileM(8, 0)
  private val colsN         = cmd.mtileN(8, 0)
  private val depthK        = cmd.mtileK(8, 0)
  private val scaleRowBytes = cuteMatrixExtension.scaleRowBytes(Tensor_K)
  lsuPkg.ms        := cmd.md(3, 0)
  lsuPkg.ls        := isStore
  lsuPkg.transpose := isTrans
  lsuPkg.isacc     := isAcc
  lsuPkg.isA       := isA
  lsuPkg.isB       := isB
  lsuPkg.baseAddr  := ZeroExt(cmd.basePA, 48)
  lsuPkg.stride    := cmd.stride(47, 0)
  lsuPkg.row       := Mux(isB, depthK, rowsM)
  lsuPkg.column    := Mux(isA, depthK, colsN)
  lsuPkg.widths    := elementWidth(tcD)
  when(isScale) {
    val groups = Mux(tcD === 5.U, (depthK +& 15.U) >> 4, (depthK +& 31.U) >> 5)
    lsuPkg.widths := MSew.scale
    lsuPkg.row    := Mux(isWhole, Tensor_MN.U, Mux(isB, colsN, rowsM))
    lsuPkg.column := Mux(isWhole, scaleRowBytes.U, groups)
    when(isWhole) { lsuPkg.stride := scaleRowBytes.U }
  }.elsewhen(isWhole) {
    // Whole transfers use the physical register layout regardless of mtile and mcfg.
    lsuPkg.widths := Mux(isAcc, MSew.e32, MSew.e8)
    lsuPkg.row    := Mux(isB, Tensor_K.U, Tensor_MN.U)
    lsuPkg.column := Mux(isA, Tensor_K.U, Tensor_MN.U)
    lsuPkg.stride := Mux(isAcc, (Tensor_MN * ResultWidthByte).U, Tensor_K.U)
  }

  private val relPkg = WireInit(0.U.asTypeOf(new AmuReleaseIO))
  relPkg.msyncRd := cmd.syncIdx(CuteMsyncRegIdxWidth - 1, 0)

  private val arithPkg = WireInit(0.U.asTypeOf(new AmuArithIO))
  arithPkg.md     := cmd.md(3, 0)
  arithPkg.opType := "b110111000".U(9.W)

  private val cuteCmdBits = WireInit(0.U.asTypeOf(new CuteAmuCtrlIO))
  when(isMma) {
    cuteCmdBits.op   := CuteAmuCtrlIO.mmaOp()
    cuteCmdBits.data := mmaPkg.asUInt
  }.elsewhen(isMem) {
    cuteCmdBits.op   := CuteAmuCtrlIO.mlsOp()
    cuteCmdBits.data := lsuPkg.asUInt
  }.elsewhen(isRel) {
    cuteCmdBits.op   := CuteAmuCtrlIO.releaseOp()
    cuteCmdBits.data := relPkg.asUInt
  }.elsewhen(isZero) {
    cuteCmdBits.op   := CuteAmuCtrlIO.arithOp()
    cuteCmdBits.data := arithPkg.asUInt
  }

  private val sendToCute = isMma || isMem || isRel || isZero
  private val debugPc = stream.bits.pc.getOrElse(0.U)
  cuteCmdBits.pc.foreach(_ := debugPc)
  cuteCmdBits.coreid.foreach(_ := io.hartId)
  cuteTop.io.ctrl2top.reset         := false.B
  cuteTop.io.ctrl2top.amuCtrl.valid := stream.valid && sendToCute
  cuteTop.io.ctrl2top.amuCtrl.bits  := cuteCmdBits
  stream.ready := sendToCute && cuteTop.io.ctrl2top.amuCtrl.ready
  when(stream.valid) { assert(sendToCute, "Unexpected committed AMU command") }

  // ===========================================================================
  // Completion & Busy Feedback
  // ===========================================================================
  cuteTop.io.ctrl2top.mrelease.ready := true.B
  private val relFire = cuteTop.io.ctrl2top.mrelease.fire
  private val relVec  = cuteTop.io.ctrl2top.mrelease.bits.msyncRd.asUInt
  io.link.feedback.releaseValid := relFire && relVec.orR
  io.link.feedback.releaseIdx   := OHToUInt(relVec).pad(5)(4, 0)

  private val recentCmd = RegNext(stream.fire, false.B)
  // CUTETOP maps backend event 0 to ownedWork and memory events 4..7 to active engines.
  private val ownedWork = cuteTop.io.perf.backendEvents(0).orR
  private val memoryActive =
    cuteTop.io.perf.memEvents(4).orR || cuteTop.io.perf.memEvents(5).orR ||
    cuteTop.io.perf.memEvents(6).orR || cuteTop.io.perf.memEvents(7).orR
  io.link.feedback.backendBusy := recentCmd || ownedWork || memoryActive || tlBusy

  // ===========================================================================
  // Difftest Probes: DiffAmuCtrlEvent & DiffMatrixStoreEvent
  // ===========================================================================
  if (outer.enableDifftest) {
    val diffAmuCtrl = DifftestModule(new DiffAmuCtrlEvent, delay = outer.amuCtrlDelay, dontCare = true)
    diffAmuCtrl.valid  := cuteTop.io.ctrl2top.amuCtrl.fire
    diffAmuCtrl.op     := cuteCmdBits.op
    diffAmuCtrl.pc     := debugPc
    diffAmuCtrl.coreid := io.hartId
    diffAmuCtrl.index  := 0.U
    when(isMma) {
      diffAmuCtrl.rm           := mmaPkg.rm
      diffAmuCtrl.md           := mmaPkg.md
      diffAmuCtrl.sat          := mmaPkg.sat
      diffAmuCtrl.ms1          := mmaPkg.ms1
      diffAmuCtrl.ms2          := mmaPkg.ms2
      diffAmuCtrl.mtilem       := mmaPkg.mtilem
      diffAmuCtrl.mtilen       := mmaPkg.mtilen
      diffAmuCtrl.mtilek       := mmaPkg.mtilek
      diffAmuCtrl.types1       := mmaPkg.types1
      diffAmuCtrl.types2       := mmaPkg.types2
      diffAmuCtrl.typed        := mmaPkg.typed
      diffAmuCtrl.isfp         := mmaPkg.isfp
      diffAmuCtrl.block_scaled := mmaPkg.blockScaled
    }
    when(isMem) {
      diffAmuCtrl.ms        := lsuPkg.ms
      diffAmuCtrl.ls        := lsuPkg.ls
      diffAmuCtrl.transpose := lsuPkg.transpose
      diffAmuCtrl.types1    := lsuPkg.isacc
      diffAmuCtrl.types2    := lsuPkg.isA
      diffAmuCtrl.base      := lsuPkg.baseAddr
      diffAmuCtrl.stride    := lsuPkg.stride
      diffAmuCtrl.row       := lsuPkg.row
      diffAmuCtrl.column    := lsuPkg.column
      diffAmuCtrl.widths    := lsuPkg.widths
    }
    when(isRel) {
      diffAmuCtrl.msyncRd := relPkg.msyncRd
    }
    when(isZero) {
      diffAmuCtrl.ms     := arithPkg.md
      diffAmuCtrl.opType := arithPkg.opType
    }

    DifftestModule.addCppMacro(
      "CONFIG_DIFF_MMA_REDUCE_WIDTH_BYTES",
      BigInt(outer.cuteParams.ReduceWidthByte),
    )
    val laneCount = math.max(AccStorer0BridgeResponseChannelCount, TrStorer0RequestChannelCount)
    require(
      laneCount >= 1 && laneCount <= TrMatrixRegNBanks,
      s"CUTE matrix-store DiffTest lane count ($laneCount) must be within [1, $TrMatrixRegNBanks]",
    )
    val diffStores = CuteDifftest.applyVec(Seq.fill(laneCount)(new DiffMatrixStoreEvent), delay = 1)
    val mmu        = outer.nativeBridge.module.io.mmu
    for (ch <- 0 until laneCount) {
      val writeReq            = mmu.Request(ch)
      val reqValid            = writeReq.fire && writeReq.bits.RequestType_isWrite
      val (tlIn, _)           = outer.tlTapNodes(ch).in(0)
      val respEncodedSourceId = tlIn.d.bits.user.lift(AmeIndexKey).getOrElse(0.U)
      val isStoreAck          = tlIn.d.bits.opcode === TLMessages.AccessAck || tlIn.d.bits.opcode === TLMessages.ReleaseAck
      val respValid           = tlIn.d.fire && isStoreAck

      diffStores(ch).coreid              := io.hartId
      diffStores(ch).index               := ch.U
      diffStores(ch).valid               := reqValid || respValid
      diffStores(ch).reqValid            := reqValid
      diffStores(ch).reqEncodedSourceId  := Mux(reqValid, writeReq.bits.RequestSourceID, 0.U)
      diffStores(ch).addr                := Mux(reqValid, writeReq.bits.RequestAddr, 0.U)
      diffStores(ch).data                := Mux(reqValid, writeReq.bits.RequestData, 0.U).asTypeOf(Vec(64, UInt(8.W)))
      diffStores(ch).respValid           := respValid
      diffStores(ch).respEncodedSourceId := Mux(respValid, respEncodedSourceId, 0.U)
    }
  }
}
