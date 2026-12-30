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
import xsai.mmu._

/**
 * Accelerator- and ISA-agnostic Decoupled Unit (DU).
 *
 * Lives on the CPU core/tile side and manages the generic decoupled execution lifecycle:
 *   - Speculative CommitOrderedQueue (commit ordering, redirect flush, single-issue bypass)
 *   - Single-outstanding base-address translation + 1-cycle fault pipeline stage
 *   - Synchronisation register file (reset / backend release / acquire blocking)
 *   - Store-buffer and backend fence draining
 *   - External CSR passthrough and context-status (setMs) aggregation
 *
 * Exposes a single `io.accel` (`DuExtensionIO[T]`) so any decoupled accelerator subsystem
 * can be wired directly to the DU at the system top level.
 */
class DecoupledUnit[T <: Data](gen: => T, val duParams: DuParams) extends Module {
  private val q    = duParams.protocol
  private val XLEN = 64

  val io = IO(new Bundle {
    val exec = new Bundle {
      val req   = Flipped(Decoupled(new ExecReq(q)))
      val resp  = Valid(new ExecResp)
      val abort = Input(Bool())
    }
    val extCsr      = new ExtCsrIO
    val retire      = Input(new Retirement(q))
    val storesEmpty = Input(Bool())
    val flushSb     = Output(Bool())
    val translation = new MmuIO(q.paBits)
    val hartId      = Input(UInt(8.W))

    // Top-level accelerator attachment port
    val accel       = new DuExtensionIO(gen, q)
  })

  private val translation = Module(new AddressTranslationController(q.paBits, duParams.bypassMmu))
  private val extTlbEntries = if (duParams.bypassMmu) 0 else duParams.extTlbEntries
  private val bridge = Module(new MmuUnit(q.paBits, extTlbEntries))
  bridge.io.port <> translation.io.mmu
  bridge.io.host <> io.translation
  bridge.io.abort := io.exec.abort
  translation.io.abort  := io.exec.abort
  translation.io.flush  := io.translation.flush

  private val commandQueue = Module(new CommitOrderedQueue(gen, q, duParams.commandDepth))
  commandQueue.io.retire := io.retire
  io.accel.backend.committedCmd <> commandQueue.io.deq

  // Synchronisation counters incremented by backend release callbacks.
  private val syncRegs = RegInit(VecInit(Seq.fill(duParams.numSyncRegs)(0.U(XLEN.W))))
  private def syncReg(index: UInt): UInt =
    if (duParams.numSyncRegs == 1) syncRegs(0)
    else syncRegs(index(log2Ceil(duParams.numSyncRegs) - 1, 0))

  when(io.accel.backend.feedback.releaseValid) {
    val rIdx = io.accel.backend.feedback.releaseIdx
    when(rIdx < duParams.numSyncRegs.U) {
      syncReg(rIdx) := syncReg(rIdx) + 1.U
    }
  }

  private val s_idle :: s_wait_translation :: s_wait_enq :: s_wait_acquire :: s_wait_fence :: s_fault :: Nil = Enum(6)
  private val state      = RegInit(s_idle)
  private val reqReg     = Reg(new ExecReq(q))
  private val paReg      = Reg(UInt(q.paBits.W))
  private val faultReg   = Reg(chiselTypeOf(translation.io.port.resp.fault))
  private val isStoreReg = Reg(Bool())

  private val currentReq = Mux(state === s_idle, io.exec.req.bits, reqReg)
  io.accel.execution.currentReq := currentReq
  io.accel.execution.issueFire  := state === s_idle && io.exec.req.fire

  private val plan   = io.accel.execution.plan
  private val action   = plan.action
  io.accel.execution.resolvedPA := Mux(
    state === s_wait_enq,
    paReg,
    Mux(action === DuExecAction.translateAndEnqueue.U, translation.io.port.resp.paddr, 0.U),
  )

  io.exec.req.ready := state === s_idle && !io.exec.abort

  private val respValid      = WireInit(false.B)
  private val respBits       = WireInit(0.U.asTypeOf(new ExecResp))
  private val directSetValid = WireInit(false.B)
  private val directSetBits  = WireInit(3.U(2.W))

  respBits.seqId := currentReq.seqId

  commandQueue.io.enq.valid         := false.B
  commandQueue.io.enq.bits.tag      := currentReq.tag
  commandQueue.io.enq.bits.cmd      := plan.cmd
  commandQueue.io.enq.bits.setDirty := plan.setDirty

  translation.io.port.req.valid      := false.B
  translation.io.port.req.bits.vaddr := plan.vaddr
  translation.io.port.req.bits.store := plan.isStore

  private def enqueueFromIdle(basePA: UInt): Unit = {
    commandQueue.io.enq.valid := true.B
    when(commandQueue.io.enq.ready) {
      respValid := true.B
    }.otherwise {
      reqReg := io.exec.req.bits
      paReg  := basePA
      state  := s_wait_enq
    }
  }

  private val drained = io.storesEmpty && commandQueue.io.empty && !io.accel.backend.feedback.backendBusy

  switch(state) {
    is(s_idle) {
      when(io.exec.req.fire) {
        switch(action) {
          is(DuExecAction.complete.U) {
            respValid             := true.B
            respBits.rdData       := plan.rdData
            respBits.illegalInstr := plan.illegalInstr
            respBits.virtualInstr := plan.virtualInstr
            when(plan.setStateValid && !plan.illegalInstr && !plan.virtualInstr) {
              directSetValid := true.B
              directSetBits  := plan.setStateBits
            }
          }

          is(DuExecAction.enqueue.U) {
            enqueueFromIdle(0.U)
          }

          is(DuExecAction.translateAndEnqueue.U) {
            translation.io.port.req.valid := true.B
            when(translation.io.port.resp.hit) {
              when(translation.io.port.resp.fault.asUInt.orR) {
                reqReg     := io.exec.req.bits
                faultReg   := translation.io.port.resp.fault
                isStoreReg := plan.isStore
                state      := s_fault
              }.otherwise {
                enqueueFromIdle(translation.io.port.resp.paddr)
              }
            }.otherwise {
              reqReg := io.exec.req.bits
              state  := s_wait_translation
            }
          }

          is(DuExecAction.resetSync.U) {
            when(plan.syncIdx >= duParams.numSyncRegs.U) {
              respBits.illegalInstr := true.B
            }.otherwise {
              syncReg(plan.syncIdx) := 0.U
              when(plan.setStateValid) {
                directSetValid := true.B
                directSetBits  := plan.setStateBits
              }
            }
            respValid := true.B
          }

          is(DuExecAction.acquire.U) {
            when(plan.syncIdx >= duParams.numSyncRegs.U) {
              respBits.illegalInstr := true.B
              respValid             := true.B
            }.otherwise {
              val curCnt = syncReg(plan.syncIdx)
              when(curCnt >= plan.acquireTarget) {
                respValid := true.B
              }.otherwise {
                reqReg := io.exec.req.bits
                state  := s_wait_acquire
              }
            }
          }

          is(DuExecAction.fence.U) {
            // Sample the store drain and backend status after entering the fence state.
            reqReg := io.exec.req.bits
            state  := s_wait_fence
          }
        }
      }
    }

    is(s_wait_translation) {
      when(io.exec.abort) {
        state := s_idle
      }.otherwise {
        when(translation.io.port.resp.hit) {
          when(translation.io.port.resp.fault.asUInt.orR) {
            faultReg   := translation.io.port.resp.fault
            isStoreReg := plan.isStore
            state      := s_fault
          }.otherwise {
            commandQueue.io.enq.valid := true.B
            when(commandQueue.io.enq.ready) {
              respValid := true.B
              state     := s_idle
            }.otherwise {
              paReg := translation.io.port.resp.paddr
              state := s_wait_enq
            }
          }
        }
      }
    }

    is(s_fault) {
      when(!io.exec.abort) {
        respValid               := true.B
        respBits.accessFault    := faultReg.af
        respBits.pageFault      := faultReg.pf
        respBits.guestPageFault := faultReg.gpf
        respBits.isStore        := isStoreReg
      }
      state := s_idle
    }

    is(s_wait_enq) {
      when(io.exec.abort) {
        state := s_idle
      }.otherwise {
        commandQueue.io.enq.valid := true.B
        when(commandQueue.io.enq.ready) {
          respValid := true.B
          state     := s_idle
        }
      }
    }

    is(s_wait_acquire) {
      when(io.exec.abort) {
        state := s_idle
      }.otherwise {
        val curCnt = syncReg(plan.syncIdx)
        when(curCnt >= plan.acquireTarget) {
          respValid := true.B
          state     := s_idle
        }
      }
    }

    is(s_wait_fence) {
      when(io.exec.abort) {
        state := s_idle
      }.otherwise {
        when(drained) {
          respValid := true.B
          state     := s_idle
        }
      }
    }
  }

  io.flushSb := !drained && !io.exec.abort && (state === s_wait_fence ||
    (io.exec.req.fire && action === DuExecAction.fence.U))

  io.exec.resp.valid := respValid
  io.exec.resp.bits  := respBits

  // Forward external CSR access to the attached accelerator and merge context-status updates.
  io.accel.csr.addr          := io.extCsr.addr
  io.accel.csr.wen           := io.extCsr.wen
  io.accel.csr.wdata         := io.extCsr.wdata
  io.accel.csr.mstatusMsOff  := io.extCsr.mstatusMsOff
  io.accel.csr.vsstatusMsOff := io.extCsr.vsstatusMsOff
  io.accel.csr.virtMode      := io.extCsr.virtMode
  io.extCsr.rdata            := io.accel.csr.rdata
  io.extCsr.hit              := io.accel.csr.hit

  private val duSetValid = directSetValid || commandQueue.io.setDirty
  private val duSetInit  = directSetValid && directSetBits === 1.U
  io.extCsr.setMs.valid := duSetValid || io.accel.csr.setMs.valid
  io.extCsr.setMs.bits  := Mux(duSetInit, 1.U, 3.U)

  io.accel.trace.resp   := io.exec.resp
  io.accel.trace.retire := io.retire
  io.accel.hartId       := io.hartId
}

/** Holds one base address translation request until completion or abort.
  * Bypasses the MMU when configured for physical addressing.
  */
class AddressTranslationController(paBits: Int, bypassMmu: Boolean) extends Module {
  val io = IO(new Bundle {
    val port   = Flipped(new TranslationIO(paBits))
    val mmu    = new TranslationIO(paBits)
    val flush  = Input(Bool())
    val abort  = Input(Bool())
  })

  private val pending = RegInit(false.B)
  private val saved   = Reg(chiselTypeOf(io.port.req.bits))
  private val request = Mux(pending, saved, io.port.req.bits)
  private val active  = (pending || io.port.req.valid) && !io.abort
  io.mmu.req.valid := active && !io.flush && !bypassMmu.B
  io.mmu.req.bits  := request
  io.port.resp     := io.mmu.resp
  io.port.resp.hit := io.mmu.req.valid && io.mmu.resp.hit
  if (bypassMmu) {
    io.port.resp.hit   := active
    io.port.resp.paddr := request.vaddr
    io.port.resp.fault := 0.U.asTypeOf(io.port.resp.fault)
  }
  when(!pending && io.port.req.valid) { saved := io.port.req.bits }
  pending := active && !io.port.resp.hit
}
