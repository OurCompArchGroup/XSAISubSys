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

package xsai.mmu

import chisel3._
import chisel3.util._
import xsai.du.TranslationIO

class MmuRequest extends Bundle {
  val vaddr = UInt(64.W)
  val store = Bool()
}

class MmuFault extends Bundle {
  val af  = Bool()
  val pf  = Bool()
  val gpf = Bool()
}

class MmuResponse(paBits: Int) extends Bundle {
  val paddr     = UInt(paBits.W)
  val fault     = new MmuFault
  val cancelled = Bool()
  // The host authorizes reuse across the whole 4 KiB page for this access type.
  val allowExtTlbRefill = Bool()
}

class MmuIO(paBits: Int) extends Bundle {
  val req = Decoupled(new MmuRequest)
  val resp = Flipped(Decoupled(new MmuResponse(paBits)))
  val flush = Input(Bool())
}

/** The controller holds req through completion. A killed request may disappear
  * or be replaced while its external response is still outstanding.
  */
class MmuUnit(paBits: Int, extTlbEntries: Int = 0) extends Module {
  val io = IO(new Bundle {
    val port = Flipped(new TranslationIO(paBits))
    val host = new MmuIO(paBits)
    val abort = Input(Bool())
  })
  require(extTlbEntries >= 0 && paBits > 0)
  val busy = RegInit(false.B)
  val discard = RegInit(false.B)
  val stop = io.abort || io.host.flush
  val req = io.host.req
  val resp = io.host.resp
  req.bits := io.port.req.bits
  val lookup = io.port.req.valid && !busy && !stop
  req.valid := lookup
  resp.ready := busy
  when(req.fire) { busy := true.B }
  when(stop && busy) { discard := true.B }
  when(resp.fire) {
    busy := false.B
    discard := false.B
  }
  val complete = resp.fire && !stop && !discard && !resp.bits.cancelled
  assert(!complete || io.port.req.valid)
  io.port.resp.hit := complete
  io.port.resp.paddr := resp.bits.paddr
  io.port.resp.fault := resp.bits.fault

  // The controller retains the original VA and access type until complete.
  if (extTlbEntries > 0) {
    val pageOffsetBits = 12
    require(paBits > pageOffsetBits, "ExtTLB requires a physical page number")
    val va = req.bits.vaddr
    val offset = va(pageOffsetBits - 1, 0)
    val key = Cat(va >> pageOffsetBits, req.bits.store)
    val valid = RegInit(VecInit(Seq.fill(extTlbEntries)(false.B)))
    val tags = Reg(Vec(extTlbEntries, chiselTypeOf(key)))
    val ppns = Reg(Vec(extTlbEntries, UInt((paBits - pageOffsetBits).W)))
    val next = Counter(extTlbEntries)
    val hits = VecInit(tags.indices.map(i => valid(i) && tags(i) === key))
    when(lookup && hits.asUInt.orR) {
      req.valid := false.B
      io.port.resp.hit := true.B
      io.port.resp.paddr := Cat(Mux1H(hits, ppns), offset)
      io.port.resp.fault := 0.U.asTypeOf(io.port.resp.fault)
    }
    when(io.host.flush) {
      valid.foreach(_ := false.B)
      next.reset()
    }.elsewhen(complete && resp.bits.allowExtTlbRefill && !resp.bits.fault.asUInt.orR) {
      assert(offset === resp.bits.paddr(pageOffsetBits - 1, 0))
      valid(next.value) := true.B
      tags(next.value) := key
      ppns(next.value) := resp.bits.paddr >> pageOffsetBits
      next.inc()
    }
  }
}
