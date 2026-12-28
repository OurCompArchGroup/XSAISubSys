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

package xsai.du

import chisel3._
import chisel3.util._

/** Backend accelerator completion callback (sync release pulse & busy indicator). */
class BackendFeedbackIO extends Bundle {
  val releaseValid = Output(Bool())
  val releaseIdx   = Output(UInt(5.W))
  val backendBusy  = Output(Bool())
}

case class DuProtocolParams(
  commitWidth:          Int,
  tagBits:              Int,
  paBits:               Int,
  trackPc:              Boolean,
  allowSameCycleCommit: Boolean = false,
  opBits:               Int     = 6,
) {
  require(commitWidth > 0 && paBits > 0)
  require(tagBits >= 2 && (!allowSameCycleCommit || commitWidth == 1))
  require(opBits > 0)
}

/** Accelerator-agnostic configuration for DecoupledUnit. */
case class DuParams(
  protocol:     DuProtocolParams,
  commandDepth: Int,
  numSyncRegs:  Int,
  bare:         Boolean = false,
) {
  require(commandDepth >= protocol.commitWidth)
  require(numSyncRegs >= 1 && numSyncRegs <= 32)
}

class Retirement(q: DuProtocolParams) extends Bundle {
  val commit    = Vec(q.commitWidth, Valid(UInt(q.tagBits.W)))
  val pc        = Vec(q.commitWidth, UInt(64.W))
  val redirect  = Valid(UInt(q.tagBits.W))
  val flushSelf = Bool()

  // The high bit is the wrap flag. The low bits order slots within one lap.
  def flushed(tag: UInt): Bool = {
    val pivot = redirect.bits
    val hi    = q.tagBits - 1
    val younger = (tag(hi) ^ pivot(hi)) ^ (tag(hi - 1, 0) > pivot(hi - 1, 0))
    redirect.valid && (younger || (flushSelf && tag === pivot))
  }

  def matches(tag: UInt): Vec[Bool] =
    VecInit(commit.map(c => c.valid && c.bits === tag && !flushed(tag)))
}

class TranslationIO(paBits: Int) extends Bundle {
  val req = Valid(new Bundle {
    val vaddr = UInt(64.W)
    val store = Bool()
  })
  val resp = Input(new Bundle {
    val hit   = Bool()
    val paddr = UInt(paBits.W)
    val fault = new Bundle {
      val af  = Bool()
      val pf  = Bool()
      val gpf = Bool()
    }
  })
}

class ExecReq(q: DuProtocolParams) extends Bundle {
  val fuOpType = UInt(q.opBits.W)
  val rs1Data  = UInt(64.W)
  val rs2Data  = UInt(64.W)
  val raw25    = UInt(25.W)
  val tag      = UInt(q.tagBits.W)
  val seqId    = UInt(2.W)
}

class ExecResp extends Bundle {
  val rdData         = UInt(64.W)
  val seqId          = UInt(2.W)
  val illegalInstr   = Bool()
  val virtualInstr   = Bool()
  val accessFault    = Bool()
  val pageFault      = Bool()
  val guestPageFault = Bool()
  val isStore        = Bool()
}

/** External CSR mirroring and extension context-status interface (e.g. mstatus.MS/XS). */
class ExtCsrIO extends Bundle {
  val addr          = Input(UInt(12.W))
  val wen           = Input(Bool())
  val wdata         = Input(UInt(64.W))
  val rdata         = Output(UInt(64.W))
  val hit           = Output(Bool())
  val mstatusMsOff  = Input(Bool())
  val vsstatusMsOff = Input(Bool())
  val virtMode      = Input(Bool())
  val setMs         = Valid(UInt(2.W))
}

/** Dequeued committed command plus optional commit-time PC metadata. */
class CommittedCommand[T <: Data](gen: => T, trackPc: Boolean) extends Bundle {
  val cmd = gen
  val pc  = Option.when(trackPc)(UInt(64.W))
}

/** Standard decoupled-execution actions requested by an ISA unit. */
object DuExecAction {
  val width               = 3
  val complete            = 0 // Single-cycle completion (normal or exception)
  val enqueue             = 1 // Enqueue directly into CommitOrderedQueue
  val translateAndEnqueue = 2 // Translate vaddr via AddressTranslationController, then enqueue
  val resetSync           = 3 // Clear syncRegs(syncIdx) and complete in 1 cycle
  val acquire             = 4 // Block until syncRegs(syncIdx) >= acquireTarget
  val fence               = 5 // Wait until storesEmpty && queue.empty && !feedback.backendBusy
}

/** Combinational dispatch descriptor produced by an ISA unit for DecoupledUnit. */
class DuExecPlan[T <: Data](gen: => T) extends Bundle {
  val action        = UInt(DuExecAction.width.W)
  // Used by `complete`:
  val rdData        = UInt(64.W)
  val illegalInstr  = Bool()
  val virtualInstr  = Bool()
  // Used by `complete` and `resetSync`:
  val setStateValid = Bool()
  val setStateBits  = UInt(2.W)
  // Used by `enqueue` and `translateAndEnqueue`:
  val cmd           = gen
  val setDirty      = Bool()
  // Used by `translateAndEnqueue`:
  val vaddr         = UInt(64.W)
  val isStore       = Bool()
  // Used by `resetSync` and `acquire`:
  val syncIdx       = UInt(5.W)
  val acquireTarget = UInt(64.W)
}

/** Request is held across translation or queue stalls. Only issueFire authorizes immediate effects. */
class DuExecutionIO[T <: Data](gen: => T, p: DuProtocolParams) extends Bundle {
  val currentReq = Output(new ExecReq(p))
  val issueFire  = Output(Bool())
  val resolvedPA = Output(UInt(p.paBits.W))
  val plan       = Input(new DuExecPlan(gen))
}

class DuBackendIO[T <: Data](gen: => T, trackPc: Boolean) extends Bundle {
  val committedCmd = Decoupled(new CommittedCommand(gen, trackPc))
  val feedback     = Flipped(new BackendFeedbackIO)
}

class DuTraceIO(p: DuProtocolParams) extends Bundle {
  val resp   = Output(Valid(new ExecResp))
  val retire = Output(new Retirement(p))
}

/** Tile-facing interface, directions relative to the DU. */
class DuExtensionIO[T <: Data](gen: => T, p: DuProtocolParams) extends Bundle {
  val execution = new DuExecutionIO(gen, p)
  val csr       = Flipped(new ExtCsrIO)
  val backend   = new DuBackendIO(gen, p.trackPc)
  val trace     = new DuTraceIO(p)
  val hartId    = Output(UInt(8.W))
}
