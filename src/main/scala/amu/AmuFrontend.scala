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

package xsai.amu

import chisel3._
import chisel3.util._

import difftest.{DiffMatrixCSRState, DiffMcfgState, DiffMsyncEvent, DifftestModule}
import xsai.du._

/** Committed physical-address micro-command from AmuFrontend to a matrix backend / GoldenModel. */
class MatrixCommand(paBits: Int, debug: Boolean) extends Bundle {
  val op       = UInt(AmuOp.width.W)
  val basePA   = UInt(paBits.W)
  val stride   = UInt(64.W)
  val md       = UInt(5.W)
  val ms1      = UInt(5.W)
  val ms2      = UInt(5.W)
  val mtileM   = UInt(16.W)
  val mtileN   = UInt(16.W)
  val mtileK   = UInt(16.W)
  val mcfg     = UInt(64.W)
  val mcfgS1   = UInt(8.W)
  val mcfgS2   = UInt(8.W)
  val mcsr     = UInt(12.W)
  val syncIdx  = UInt(5.W)
  val debug_pc = Option.when(debug)(UInt(64.W))

  def assignPayloadFrom(other: MatrixCommand): Unit = {
    op      := other.op
    basePA  := other.basePA
    stride  := other.stride
    md      := other.md
    ms1     := other.ms1
    ms2     := other.ms2
    mtileM  := other.mtileM
    mtileN  := other.mtileN
    mtileK  := other.mtileK
    mcfg    := other.mcfg
    mcfgS1  := other.mcfgS1
    mcfgS2  := other.mcfgS2
    mcsr    := other.mcsr
    syncIdx := other.syncIdx
  }
}

/** Narrow matrix command/feedback link between AmuFrontend and a matrix backend engine. */
class MatrixLinkIO(paBits: Int, debug: Boolean) extends AccelLinkIO(new MatrixCommand(paBits, debug))

/** Backend-agnostic AMU ISA capability descriptor consumed by AmuFrontend. */
case class MatrixIsaCaps(
  enableScalingFactor: Boolean  = false,
  supportedScaleTypes: Set[Int] = Set.empty,
)

/** Configuration for AmuFrontend (AMU architectural state, CSRs, legality checks & DiffTest). */
case class AmuParams(
  queue:         QueueParams,
  numSyncRegs:   Int,
  tlenb:         Int,
  trlenb:        Int,
  alenb:         Int,
  csrWriteDirty: Boolean       = false,
  mcfgDelay:     Int           = 0,
  msyncDelay:    Int           = 1,
  isaCaps:       MatrixIsaCaps = MatrixIsaCaps(),
) {
  require(numSyncRegs >= 1 && numSyncRegs <= 32)

  def toDuParams(bare: Boolean = false): DuParams = DuParams(
    queue       = queue,
    numSyncRegs = numSyncRegs,
    bare        = bare,
  )
}

/**
 * Top-level AMU Matrix Extension frontend attached to a core-side DecoupledUnit via `DuAccelPortIO`.
 *
 * Owns AMU architectural state (mcfg, mcsr, mtile{M,N,K}), matrix CSR mirroring,
 * AMU type/shape legality checks, MatrixCommand packing, and AMU DiffTest probes.
 * Drives a backend matrix engine (e.g. CuteAdapter) through `io.cmd` / `io.feedback`.
 */
class AmuFrontend(val amuParams: AmuParams) extends Module {
  private val q    = amuParams.queue
  private val XLEN = 64

  val io = IO(new Bundle {
    val du       = Flipped(new DuAccelPortIO(new MatrixCommand(q.paBits, false), q))
    val cmd      = Decoupled(new MatrixCommand(q.paBits, q.trackPc))
    val feedback = Flipped(new AccelFeedbackIO)
  })

  // Forward committed command queue & backend completion feedback.
  io.cmd.valid := io.du.deq.valid
  io.cmd.bits.assignPayloadFrom(io.du.deq.bits.cmd)
  io.cmd.bits.debug_pc.foreach(_ := io.du.deq.bits.pc.getOrElse(0.U))
  io.du.deq.ready := io.cmd.ready
  io.du.feedback  <> io.feedback

  // ===========================================================================
  // AMU Architectural State Registers
  // ===========================================================================
  private val mcfgTable = RegInit(VecInit(Seq.fill(8)(0.U(XLEN.W))))
  private val mcsrReg   = RegInit(0.U(12.W))
  private val mtileMReg = RegInit(0.U(XLEN.W))
  private val mtileNReg = RegInit(0.U(XLEN.W))
  private val mtileKReg = RegInit(0.U(XLEN.W))

  private val rowNum = amuParams.tlenb / amuParams.trlenb
  private val arlenb = amuParams.alenb / rowNum

  private def isSupportedMcfg(raw: UInt): Bool =
    raw(7, 4) === 0.U

  private def supportsScaleType(tc: UInt): Bool =
    amuParams.isaCaps.supportedScaleTypes.toSeq.sorted
      .map(code => tc === code.U)
      .foldLeft(false.B)(_ || _)

  private def trlenElems(tc: UInt): UInt = MuxLookup(tc, 0.U(16.W))(Seq(
    0.U  -> (amuParams.trlenb * 2).U,
    1.U  -> (amuParams.trlenb * 2).U,
    2.U  -> amuParams.trlenb.U,
    3.U  -> amuParams.trlenb.U,
    4.U  -> (amuParams.trlenb / 4).U,
    5.U  -> (amuParams.trlenb * 2).U,
    6.U  -> (amuParams.trlenb * 2).U,
    7.U  -> amuParams.trlenb.U,
    8.U  -> amuParams.trlenb.U,
    9.U  -> (amuParams.trlenb / 2).U,
    10.U -> (amuParams.trlenb / 2).U,
    11.U -> (amuParams.trlenb / 4).U,
    12.U -> (amuParams.trlenb / 4).U,
    13.U -> (amuParams.trlenb * 2).U,
    14.U -> amuParams.trlenb.U,
    15.U -> amuParams.trlenb.U,
  ))

  private def arlenElems(tc: UInt): UInt = MuxLookup(tc, 0.U(16.W))(Seq(
    0.U  -> (arlenb * 2).U,
    1.U  -> (arlenb * 2).U,
    2.U  -> arlenb.U,
    3.U  -> arlenb.U,
    4.U  -> (arlenb / 4).U,
    5.U  -> (arlenb * 2).U,
    6.U  -> (arlenb * 2).U,
    7.U  -> arlenb.U,
    8.U  -> arlenb.U,
    9.U  -> (arlenb / 2).U,
    10.U -> (arlenb / 2).U,
    11.U -> (arlenb / 4).U,
    12.U -> (arlenb / 4).U,
    13.U -> (arlenb * 2).U,
    14.U -> arlenb.U,
    15.U -> arlenb.U,
  ))

  private def isSupportedMmaTriple(tcS1: UInt, tcS2: UInt, tcD: UInt): Bool = {
    val sameScaled = supportsScaleType(tcS1) && tcS1 === tcS2 && tcD === 12.U
    val isInt8S1   = tcS1 === 2.U || tcS1 === 3.U
    val isInt8S2   = tcS2 === 2.U || tcS2 === 3.U
    val isInt4S1   = tcS1 === 0.U || tcS1 === 1.U
    val isInt4S2   = tcS2 === 0.U || tcS2 === 1.U
    val sameFp8    = (tcS1 === 7.U && tcS2 === 7.U) || (tcS1 === 8.U && tcS2 === 8.U)
    (isInt8S1 && isInt8S2 && tcD === 4.U) ||
    (isInt4S1 && isInt4S2 && tcD === 4.U) ||
    (sameFp8 && (tcD === 9.U || tcD === 10.U || tcD === 12.U)) ||
    (tcS1 === 9.U && tcS2 === 9.U && (tcD === 9.U || tcD === 12.U)) ||
    (tcS1 === 10.U && tcS2 === 10.U && tcD === 12.U) ||
    (tcS1 === 11.U && tcS2 === 11.U && tcD === 12.U) ||
    (tcS1 === 12.U && tcS2 === 12.U && tcD === 12.U) ||
    sameScaled
  }

  // ===========================================================================
  // Matrix CSR Mirroring (0x802, 0x806..0x80a, 0xcc1..0xcc7)
  // ===========================================================================
  private val extCsr  = io.du.extCsr
  private val csrAddr = extCsr.addr
  extCsr.hit := AmuCSRs.isMatrixCsr(csrAddr)

  extCsr.rdata := MuxLookup(csrAddr, 0.U(XLEN.W))(Seq(
    AmuCSRs.Mcsr.U    -> Cat(0.U((XLEN - 12).W), mcsrReg),
    AmuCSRs.Mxrm.U    -> Cat(0.U((XLEN - 2).W), mcsrReg(1, 0)),
    AmuCSRs.Msat.U    -> Cat(0.U((XLEN - 1).W), mcsrReg(2)),
    AmuCSRs.Mfflags.U -> Cat(0.U((XLEN - 5).W), mcsrReg(7, 3)),
    AmuCSRs.Mfrm.U    -> Cat(0.U((XLEN - 3).W), mcsrReg(10, 8)),
    AmuCSRs.Msaten.U  -> Cat(0.U((XLEN - 1).W), mcsrReg(11)),
    AmuCSRs.Tlenb.U   -> amuParams.tlenb.U(XLEN.W),
    AmuCSRs.Trlenb.U  -> amuParams.trlenb.U(XLEN.W),
    AmuCSRs.Alenb.U   -> amuParams.alenb.U(XLEN.W),
    AmuCSRs.Mtilem.U  -> mtileMReg,
    AmuCSRs.Mtilen.U  -> mtileNReg,
    AmuCSRs.Mtilek.U  -> mtileKReg,
    AmuCSRs.Msync.U   -> amuParams.numSyncRegs.U(XLEN.W),
  ))

  private val csrMsAllowed  = !extCsr.mstatusMsOff && !(extCsr.virtMode && extCsr.vsstatusMsOff)
  private val csrWriteDirty = WireDefault(false.B)
  when(extCsr.wen && extCsr.hit && csrMsAllowed) {
    switch(csrAddr) {
      is(AmuCSRs.Mcsr.U)    { mcsrReg := extCsr.wdata(11, 0); csrWriteDirty := true.B }
      is(AmuCSRs.Mxrm.U)    { mcsrReg := Cat(mcsrReg(11, 2), extCsr.wdata(1, 0)); csrWriteDirty := true.B }
      is(AmuCSRs.Msat.U)    { mcsrReg := Cat(mcsrReg(11, 3), extCsr.wdata(0), mcsrReg(1, 0)); csrWriteDirty := true.B }
      is(AmuCSRs.Mfflags.U) { mcsrReg := Cat(mcsrReg(11, 8), extCsr.wdata(4, 0), mcsrReg(2, 0)); csrWriteDirty := true.B }
      is(AmuCSRs.Mfrm.U)    { mcsrReg := Cat(mcsrReg(11), extCsr.wdata(2, 0), mcsrReg(7, 0)); csrWriteDirty := true.B }
      is(AmuCSRs.Msaten.U)  { mcsrReg := Cat(extCsr.wdata(0), mcsrReg(10, 0)); csrWriteDirty := true.B }
    }
  }
  extCsr.setMs.valid := amuParams.csrWriteDirty.B && csrWriteDirty
  extCsr.setMs.bits  := 3.U

  // ===========================================================================
  // AMU Instruction Decode, Legality Checks & Dispatch -> DecoupledUnit
  // ===========================================================================
  private val activeReq = io.du.activeReq
  private val activeOp  = activeReq.fuOpType
  private val fields    = activeReq.raw25.asTypeOf(new AmuRawInstFields)

  // Highest-priority MS permission check
  private val permIllegal = extCsr.mstatusMsOff
  private val permVirtual = !extCsr.mstatusMsOff && extCsr.virtMode && extCsr.vsstatusMsOff
  private val permFault   = permIllegal || permVirtual

  private val cmdPayload = Wire(new MatrixCommand(q.paBits, false))
  cmdPayload.op      := activeOp
  cmdPayload.basePA  := io.du.resolvedPA
  cmdPayload.stride  := activeReq.rs2Data
  cmdPayload.md      := fields.md
  cmdPayload.ms1     := fields.ms1
  cmdPayload.ms2     := fields.ms2
  cmdPayload.mtileM  := mtileMReg(15, 0)
  cmdPayload.mtileN  := mtileNReg(15, 0)
  cmdPayload.mtileK  := mtileKReg(15, 0)
  cmdPayload.mcfg    := mcfgTable(fields.mcfgWriteIdx)
  cmdPayload.mcfgS1  := mcfgTable(fields.ms1(2, 0))(7, 0)
  cmdPayload.mcfgS2  := mcfgTable(fields.ms2(2, 0))(7, 0)
  cmdPayload.mcsr    := mcsrReg
  cmdPayload.syncIdx := fields.syncIdx

  private val dispatch = WireInit(0.U.asTypeOf(new DuDispatch(new MatrixCommand(q.paBits, false))))
  dispatch.action        := DuActionKind.complete.U
  dispatch.cmd           := cmdPayload
  dispatch.setDirty      := AmuOp.setsMsDirty(activeOp)
  dispatch.vaddr         := activeReq.rs1Data
  dispatch.isStore       := AmuOp.isMatrixStore(activeOp)
  dispatch.syncIdx       := fields.syncIdx
  dispatch.acquireTarget := activeReq.rs1Data

  when(permFault && activeOp =/= AmuOp.minit.U) {
    dispatch.action       := DuActionKind.complete.U
    dispatch.illegalInstr := permIllegal
    dispatch.virtualInstr := permVirtual
  }.elsewhen(activeOp === AmuOp.msetcfg.U) {
    val illegal = fields.md(4, 3).orR || !isSupportedMcfg(activeReq.rs1Data)
    dispatch.action        := DuActionKind.complete.U
    dispatch.illegalInstr  := illegal
    dispatch.setStateValid := !illegal
    dispatch.setStateBits  := 3.U
    when(io.du.activeFire && !illegal) {
      mcfgTable(fields.mcfgWriteIdx) := activeReq.rs1Data
    }
  }.elsewhen(activeOp === AmuOp.mgetcfg.U) {
    val illegal = fields.ms1(4, 3).orR
    dispatch.action       := DuActionKind.complete.U
    dispatch.illegalInstr := illegal
    dispatch.rdData       := Mux(illegal, 0.U, mcfgTable(fields.mcfgReadIdx))
  }.elsewhen(activeOp === AmuOp.minit.U) {
    dispatch.action        := DuActionKind.complete.U
    dispatch.setStateValid := true.B
    dispatch.setStateBits  := 1.U
  }.elsewhen(AmuOp.isSetTile(activeOp)) {
    val rawDim = Mux(AmuOp.isSetTileImm(activeOp), Cat(0.U((XLEN - 10).W), fields.tileImm10), activeReq.rs1Data)
    dispatch.action        := DuActionKind.complete.U
    dispatch.setStateValid := true.B
    dispatch.setStateBits  := 3.U
    when(io.du.activeFire) {
      when(activeOp === AmuOp.msettilem.U || activeOp === AmuOp.msettilemi.U) {
        mtileMReg := rawDim
      }.elsewhen(activeOp === AmuOp.msettilen.U || activeOp === AmuOp.msettileni.U) {
        mtileNReg := rawDim
      }.otherwise {
        mtileKReg := rawDim
      }
    }
  }.elsewhen(activeOp === AmuOp.msyncregreset.U) {
    dispatch.action        := DuActionKind.resetSync.U
    dispatch.setStateValid := true.B
    dispatch.setStateBits  := 3.U
  }.elsewhen(AmuOp.isMatrixMem(activeOp)) {
    val isScale      = AmuOp.isScaleMem(activeOp)
    val isWhole      = AmuOp.isWholeReg(activeOp, fields.ms2)
    val isMatC       = AmuOp.isMatrixC(activeOp)
    val isMatA       = AmuOp.isMatrixA(activeOp)
    val illegalReg   = Mux(isMatC, !fields.md(2), fields.md(2)) || fields.md(4, 3).orR
    val memCfg       = mcfgTable(fields.mcfgWriteIdx)
    val memTc        = memCfg(3, 0)
    val illegalShape = Mux(
      isMatA,
      mtileMReg > rowNum.U || mtileKReg > trlenElems(memTc),
      Mux(
        isMatC,
        mtileMReg > rowNum.U || mtileNReg > arlenElems(memTc),
        mtileNReg > rowNum.U || mtileKReg > trlenElems(memTc),
      ),
    )
    val scaledElem  = supportsScaleType(memTc)
    val illegalType = (isScale && !scaledElem) || (isMatC && scaledElem)
    val illegalMem  = illegalReg || (isScale && !amuParams.isaCaps.enableScalingFactor.B) ||
      (!isWhole && (!isSupportedMcfg(memCfg) || illegalType || illegalShape))
    val emptyScale = isScale && !isWhole &&
      (Mux(isMatA, mtileMReg === 0.U, mtileNReg === 0.U) || mtileKReg === 0.U)
    when(illegalMem) {
      dispatch.action       := DuActionKind.complete.U
      dispatch.illegalInstr := true.B
    }.elsewhen(emptyScale) {
      // Preserve command ordering and load dirty tracking without translating an unused address.
      dispatch.action := DuActionKind.enqueue.U
    }.otherwise {
      dispatch.action := DuActionKind.translateAndEnqueue.U
    }
  }.elsewhen(activeOp === AmuOp.mmacc.U || activeOp === AmuOp.mzero.U || activeOp === AmuOp.mrelease.U) {
    val cfgS1 = mcfgTable(fields.ms1(2, 0))
    val cfgS2 = mcfgTable(fields.ms2(2, 0))
    val cfgD  = mcfgTable(fields.md(2, 0))
    val illegalMmacc = (activeOp === AmuOp.mmacc.U) && (
      !fields.md(2) || fields.md(4, 3).orR || fields.ms1(4, 2).orR || fields.ms2(4, 2).orR ||
        !isSupportedMcfg(cfgS1) || !isSupportedMcfg(cfgS2) || !isSupportedMcfg(cfgD) ||
        !isSupportedMmaTriple(cfgS1(3, 0), cfgS2(3, 0), cfgD(3, 0)) ||
        mtileMReg > rowNum.U || mtileNReg > rowNum.U ||
        mtileNReg > arlenElems(cfgD(3, 0)) ||
        mtileKReg > trlenElems(cfgS1(3, 0)) || mtileKReg > trlenElems(cfgS2(3, 0))
    )
    val illegalMzero    = (activeOp === AmuOp.mzero.U) && fields.md(4, 3).orR
    val illegalMrelease = (activeOp === AmuOp.mrelease.U) && (fields.syncIdx >= amuParams.numSyncRegs.U)
    when(illegalMmacc || illegalMzero || illegalMrelease) {
      dispatch.action       := DuActionKind.complete.U
      dispatch.illegalInstr := true.B
    }.otherwise {
      dispatch.action := DuActionKind.enqueue.U
    }
  }.elsewhen(activeOp === AmuOp.macquire.U) {
    dispatch.action := DuActionKind.acquire.U
  }.elsewhen(activeOp === AmuOp.mfence.U) {
    dispatch.action := DuActionKind.fence.U
  }.otherwise {
    dispatch.action       := DuActionKind.complete.U
    dispatch.illegalInstr := true.B
  }

  io.du.dispatch := dispatch

  // ===========================================================================
  // AMU Difftest Probes: DiffMatrixCSRState, DiffMcfgState, DiffMsyncEvent
  // ===========================================================================
  if (q.debug) {
    DifftestModule.addCppMacro("CONFIG_DIFF_AMU_ARLEN", BigInt(arlenb * 8))
    DifftestModule.addCppMacro("CONFIG_DIFF_AMU_TRLEN", BigInt(amuParams.trlenb * 8))

    val diffMatrixCSR = DifftestModule(new DiffMatrixCSRState)
    diffMatrixCSR.coreid  := io.du.hartId
    diffMatrixCSR.mcsr    := Cat(0.U((XLEN - 12).W), mcsrReg)
    diffMatrixCSR.mxrm    := Cat(0.U((XLEN - 2).W), mcsrReg(1, 0))
    diffMatrixCSR.msat    := Cat(0.U((XLEN - 1).W), mcsrReg(2))
    diffMatrixCSR.mfflags := Cat(0.U((XLEN - 5).W), mcsrReg(7, 3))
    diffMatrixCSR.mfrm    := Cat(0.U((XLEN - 3).W), mcsrReg(10, 8))
    diffMatrixCSR.msaten  := Cat(0.U((XLEN - 1).W), mcsrReg(11))
    diffMatrixCSR.tlenb   := amuParams.tlenb.U(XLEN.W)
    diffMatrixCSR.trlenb  := amuParams.trlenb.U(XLEN.W)
    diffMatrixCSR.alenb   := amuParams.alenb.U(XLEN.W)
    diffMatrixCSR.mtilem  := mtileMReg
    diffMatrixCSR.mtilen  := mtileNReg
    diffMatrixCSR.mtilek  := mtileKReg
    diffMatrixCSR.msync   := amuParams.numSyncRegs.U(XLEN.W)

    val diffMcfg = DifftestModule(new DiffMcfgState, delay = amuParams.mcfgDelay)
    diffMcfg.coreid := io.du.hartId
    diffMcfg.value  := mcfgTable

    // A synchronous operation may retire immediately or wait for a later commit.
    val respValid = io.du.resp.valid
    val respBits  = io.du.resp.bits
    val sync      = activeOp === AmuOp.msyncregreset.U || activeOp === AmuOp.macquire.U || activeOp === AmuOp.mfence.U
    val issued    = respValid && sync && !respBits.illegalInstr && !respBits.virtualInstr &&
      !io.du.retire.flushed(activeReq.tag)
    val pending   = RegInit(false.B)
    val tag       = Reg(UInt(q.tagBits.W))
    val op        = Reg(UInt(2.W))
    val rd        = Reg(UInt(5.W))
    val syncOp    = Mux(activeOp === AmuOp.msyncregreset.U, 0.U, Mux(activeOp === AmuOp.macquire.U, 1.U, 2.U))
    val syncRd    = Mux(activeOp === AmuOp.mfence.U, 0.U, fields.syncIdx)
    val immediate = q.retireOnIssue.B && issued
    val hits      = io.du.retire.matches(Mux(immediate, activeReq.tag, tag))
    val committed = (pending || immediate) && hits.asUInt.orR
    when(io.du.retire.flushed(tag) || committed) { pending := false.B }
    when(issued && !(immediate && committed)) {
      pending := true.B
      tag     := activeReq.tag
      op      := syncOp
      rd      := syncRd
    }
    val diffMsync = DifftestModule(new DiffMsyncEvent, delay = amuParams.msyncDelay)
    diffMsync.valid   := committed
    diffMsync.coreid  := io.du.hartId
    diffMsync.index   := 0.U
    diffMsync.op      := Mux(immediate, syncOp, op)
    diffMsync.msyncRd := Mux(immediate, syncRd, rd)
    diffMsync.pc      := Mux1H(hits, io.du.retire.pc)
  }
}
