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

/**
 * Accelerator- and ISA-agnostic Decoupled Unit (DU).
 *
 * Lives on the CPU core/tile side and manages the generic decoupled execution lifecycle:
 *   - Speculative PreCommitQueue (commit ordering, redirect flush, single-issue bypass)
 *   - Single-outstanding base-address uTLB + 1-cycle fault pipeline stage
 *   - Synchronisation register file (reset / backend release / acquire blocking)
 *   - Store-buffer and backend fence draining
 *   - External CSR passthrough and context-status (setMs) aggregation
 *
 * Exposes a single `io.accel` (`DuAccelPortIO[T]`) so any decoupled accelerator subsystem
 * can be wired directly to the DU at the system top level.
 */
class DecoupledUnit[T <: Data](gen: => T, val duParams: DuParams) extends Module {
  private val q    = duParams.queue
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
    val sfence      = Input(Bool())
    val translation = new TranslationIO(q.paBits)
    val hartId      = Input(UInt(8.W))

    // Top-level accelerator attachment port
    val accel       = new DuAccelPortIO(gen, q)
  })

  private val utlb = Module(new SingleAddrUTlb(q.paBits, duParams.bare))
  utlb.io.mmu    <> io.translation
  utlb.io.abort  := io.exec.abort
  utlb.io.sfence := io.sfence

  private val preCommit = Module(new PreCommitQueue(gen, q))
  preCommit.io.retire := io.retire
  io.accel.deq        <> preCommit.io.deq

  // Synchronisation counters incremented by backend release callbacks.
  private val syncRegs = RegInit(VecInit(Seq.fill(duParams.numSyncRegs)(0.U(XLEN.W))))
  private def syncReg(index: UInt): UInt =
    if (duParams.numSyncRegs == 1) syncRegs(0)
    else syncRegs(index(log2Ceil(duParams.numSyncRegs) - 1, 0))

  when(io.accel.feedback.releaseValid) {
    val rIdx = io.accel.feedback.releaseIdx
    when(rIdx < duParams.numSyncRegs.U) {
      syncReg(rIdx) := syncReg(rIdx) + 1.U
    }
  }

  private val s_idle :: s_wait_utlb :: s_wait_enq :: s_wait_acquire :: s_wait_fence :: s_fault :: Nil = Enum(6)
  private val state      = RegInit(s_idle)
  private val reqReg     = Reg(new ExecReq(q))
  private val paReg      = Reg(UInt(q.paBits.W))
  private val faultReg   = Reg(chiselTypeOf(utlb.io.port.resp.fault))
  private val isStoreReg = Reg(Bool())

  private val activeReq = Mux(state === s_idle, io.exec.req.bits, reqReg)
  io.accel.activeReq  := activeReq
  io.accel.activeFire := state === s_idle && io.exec.req.fire

  private val dispatch = io.accel.dispatch
  private val action   = dispatch.action
  io.accel.resolvedPA := Mux(
    state === s_wait_enq,
    paReg,
    Mux(action === DuActionKind.translateAndEnqueue.U, utlb.io.port.resp.paddr, 0.U),
  )

  io.exec.req.ready := state === s_idle && !io.exec.abort

  private val respValid      = WireInit(false.B)
  private val respBits       = WireInit(0.U.asTypeOf(new ExecResp))
  private val directSetValid = WireInit(false.B)
  private val directSetBits  = WireInit(3.U(2.W))

  respBits.seqId := activeReq.seqId

  preCommit.io.enq.valid         := false.B
  preCommit.io.enq.bits.tag      := activeReq.tag
  preCommit.io.enq.bits.cmd      := dispatch.cmd
  preCommit.io.enq.bits.setDirty := dispatch.setDirty

  utlb.io.port.req.valid      := false.B
  utlb.io.port.req.bits.vaddr := dispatch.vaddr
  utlb.io.port.req.bits.store := dispatch.isStore

  private def enqueueFromIdle(basePA: UInt): Unit = {
    preCommit.io.enq.valid := true.B
    when(preCommit.io.enq.ready) {
      respValid := true.B
    }.otherwise {
      reqReg := io.exec.req.bits
      paReg  := basePA
      state  := s_wait_enq
    }
  }

  switch(state) {
    is(s_idle) {
      when(io.exec.req.fire) {
        switch(action) {
          is(DuActionKind.complete.U) {
            respValid             := true.B
            respBits.rdData       := dispatch.rdData
            respBits.illegalInstr := dispatch.illegalInstr
            respBits.virtualInstr := dispatch.virtualInstr
            when(dispatch.setStateValid && !dispatch.illegalInstr && !dispatch.virtualInstr) {
              directSetValid := true.B
              directSetBits  := dispatch.setStateBits
            }
          }

          is(DuActionKind.enqueue.U) {
            enqueueFromIdle(0.U)
          }

          is(DuActionKind.translateAndEnqueue.U) {
            utlb.io.port.req.valid := true.B
            when(utlb.io.port.resp.hit) {
              when(utlb.io.port.resp.fault.asUInt.orR) {
                reqReg     := io.exec.req.bits
                faultReg   := utlb.io.port.resp.fault
                isStoreReg := dispatch.isStore
                state      := s_fault
              }.otherwise {
                enqueueFromIdle(utlb.io.port.resp.paddr)
              }
            }.otherwise {
              reqReg := io.exec.req.bits
              state  := s_wait_utlb
            }
          }

          is(DuActionKind.resetSync.U) {
            when(dispatch.syncIdx >= duParams.numSyncRegs.U) {
              respBits.illegalInstr := true.B
            }.otherwise {
              syncReg(dispatch.syncIdx) := 0.U
              when(dispatch.setStateValid) {
                directSetValid := true.B
                directSetBits  := dispatch.setStateBits
              }
            }
            respValid := true.B
          }

          is(DuActionKind.acquire.U) {
            when(dispatch.syncIdx >= duParams.numSyncRegs.U) {
              respBits.illegalInstr := true.B
              respValid             := true.B
            }.otherwise {
              val curCnt = syncReg(dispatch.syncIdx)
              when(curCnt >= dispatch.acquireTarget) {
                respValid := true.B
              }.otherwise {
                reqReg := io.exec.req.bits
                state  := s_wait_acquire
              }
            }
          }

          is(DuActionKind.fence.U) {
            // Sample the store drain and backend status after entering the fence state.
            reqReg := io.exec.req.bits
            state  := s_wait_fence
          }
        }
      }
    }

    is(s_wait_utlb) {
      when(io.exec.abort) {
        state := s_idle
      }.otherwise {
        when(utlb.io.port.resp.hit) {
          when(utlb.io.port.resp.fault.asUInt.orR) {
            faultReg   := utlb.io.port.resp.fault
            isStoreReg := dispatch.isStore
            state      := s_fault
          }.otherwise {
            preCommit.io.enq.valid := true.B
            when(preCommit.io.enq.ready) {
              respValid := true.B
              state     := s_idle
            }.otherwise {
              paReg := utlb.io.port.resp.paddr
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
        preCommit.io.enq.valid := true.B
        when(preCommit.io.enq.ready) {
          respValid := true.B
          state     := s_idle
        }
      }
    }

    is(s_wait_acquire) {
      when(io.exec.abort) {
        state := s_idle
      }.otherwise {
        val curCnt = syncReg(dispatch.syncIdx)
        when(curCnt >= dispatch.acquireTarget) {
          respValid := true.B
          state     := s_idle
        }
      }
    }

    is(s_wait_fence) {
      when(io.exec.abort) {
        state := s_idle
      }.otherwise {
        val fenceDone = io.storesEmpty && preCommit.io.empty && !io.accel.feedback.memBusy
        when(fenceDone) {
          respValid := true.B
          state     := s_idle
        }
      }
    }
  }

  private val draining = !io.storesEmpty || !preCommit.io.empty || io.accel.feedback.memBusy
  io.flushSb := draining && !io.exec.abort && (state === s_wait_fence ||
    (io.exec.req.fire && action === DuActionKind.fence.U))

  io.exec.resp.valid := respValid
  io.exec.resp.bits  := respBits

  // Forward external CSR access to the attached accelerator and merge context-status updates.
  io.accel.extCsr.addr          := io.extCsr.addr
  io.accel.extCsr.wen           := io.extCsr.wen
  io.accel.extCsr.wdata         := io.extCsr.wdata
  io.accel.extCsr.mstatusMsOff  := io.extCsr.mstatusMsOff
  io.accel.extCsr.vsstatusMsOff := io.extCsr.vsstatusMsOff
  io.accel.extCsr.virtMode      := io.extCsr.virtMode
  io.extCsr.rdata               := io.accel.extCsr.rdata
  io.extCsr.hit                 := io.accel.extCsr.hit

  private val duSetValid = directSetValid || preCommit.io.setDirty
  private val duSetInit  = directSetValid && directSetBits === 1.U
  io.extCsr.setMs.valid := duSetValid || io.accel.extCsr.setMs.valid
  io.extCsr.setMs.bits  := Mux(duSetInit, 1.U, 3.U)

  io.accel.resp   := io.exec.resp
  io.accel.retire := io.retire
  io.accel.hartId := io.hartId
}
