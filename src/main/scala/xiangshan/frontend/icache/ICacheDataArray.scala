// Copyright (c) 2024-2025 Beijing Institute of Open Source Chip (BOSC)
// Copyright (c) 2020-2025 Institute of Computing Technology, Chinese Academy of Sciences
// Copyright (c) 2020-2021 Peng Cheng Laboratory
//
// XiangShan is licensed under Mulan PSL v2.
// You can use this software according to the terms and conditions of the Mulan PSL v2.
// You may obtain a copy of Mulan PSL v2 at:
//          https://license.coscl.org.cn/MulanPSL2
//
// THIS SOFTWARE IS PROVIDED ON AN "AS IS" BASIS, WITHOUT WARRANTIES OF ANY KIND,
// EITHER EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO NON-INFRINGEMENT,
// MERCHANTABILITY OR FIT FOR A PARTICULAR PURPOSE.
//
// See the Mulan PSL v2 for more details.

package xiangshan.frontend.icache

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters

class ICacheDataArray(implicit p: Parameters) extends ICacheModule with ICacheDataHelper {
  class ICacheDataArrayIO(implicit p: Parameters) extends ICacheBundle {
    val write: DataWriteBundle = Flipped(new DataWriteBundle)
    val read:  DataReadBundle  = Flipped(new DataReadBundle)
  }

  val io: ICacheDataArrayIO = IO(new ICacheDataArrayIO)

  // sanity check
  require(DataSramWidth == (new ICacheDataEntry).getWidth)

  private val banks = Seq.tabulate(DataBanks)(i => Module(new ICacheDataBank(i)))

  /* *** read *** */
  private val r0_valid = io.read.req.valid
  private val r0_req   = io.read.req.bits

  io.read.req.ready := banks.map(_.io.read.req.ready).reduce(_ && _)

  // Save req->(bank, way) ownership to route SRAM response back per-req in the next cycle.
  private val r0_reqPerBankWayMask = Wire(Vec(MaxFetchReqNum, Vec(DataBanks, UInt(nWays.W))))

  banks.zipWithIndex.foreach { case (bank, bankIdx) =>
    val reqReadBankValid = VecInit((0 until MaxFetchReqNum).map { reqIdx =>
      val lineSel = r0_req(reqIdx).lineSel(bankIdx)
      r0_req(reqIdx).valid && r0_req(reqIdx).bankSel(lineSel)(bankIdx)
    })
    val reqReadSetIdx = VecInit((0 until MaxFetchReqNum).map { reqIdx =>
      val lineSel = r0_req(reqIdx).lineSel(bankIdx)
      r0_req(reqIdx).vSetIdx(lineSel)
    })
    val reqWayMask = VecInit((0 until MaxFetchReqNum).map { reqIdx =>
      val lineSel = r0_req(reqIdx).lineSel(bankIdx)
      r0_req(reqIdx).waymask(lineSel)
    })
    val reqReadWayValid = VecInit((0 until MaxFetchReqNum).map { reqIdx =>
      Fill(nWays, reqReadBankValid(reqIdx)) & reqWayMask(reqIdx)
    })

    (0 until MaxFetchReqNum).foreach(reqIdx => r0_reqPerBankWayMask(reqIdx)(bankIdx) := reqReadWayValid(reqIdx))

    val perWayReadValid  = Wire(Vec(nWays, Bool()))
    val perWayReadSetIdx = Wire(Vec(nWays, UInt(idxBits.W)))

    (0 until nWays).foreach { wayIdx =>
      val reqSelOH = VecInit((0 until MaxFetchReqNum).map(reqIdx => reqReadWayValid(reqIdx)(wayIdx)))
      perWayReadValid(wayIdx)  := reqSelOH.reduce(_ || _)
      perWayReadSetIdx(wayIdx) := Mux1H(reqSelOH, reqReadSetIdx)

      when(r0_valid) {
        assert(PopCount(reqSelOH) <= 1.U, "one way cannot be selected by multiple reqs!")
      }
    }
    bank.io.read.req.valid        := r0_valid && reqReadBankValid.reduce(_ || _)
    bank.io.read.req.bits.setIdx  := perWayReadSetIdx
    bank.io.read.req.bits.waymask := perWayReadValid.asUInt
  }

  private val r1_reqPerBankWayMask = RegEnable(r0_reqPerBankWayMask, io.read.req.fire)

  (0 until MaxFetchReqNum).foreach { reqIdx =>
    (0 until DataBanks).foreach { bankIdx =>
      val wayMask = r1_reqPerBankWayMask(reqIdx)(bankIdx)
      io.read.resp(reqIdx).datas(bankIdx) := Mux1H(wayMask, banks(bankIdx).io.read.resp.entries.map(_.data))
      io.read.resp(reqIdx).codes(bankIdx) := Mux1H(wayMask, banks(bankIdx).io.read.resp.entries.map(_.code))
    }
  }

  // TEST: force ECC to fail by setting parity codes to 0
  if (ForceDataEccFail) {
    io.read.resp.foreach(_.codes.foreach(_ := 0.U))
  }

  /* *** write *** */
  private val w0_valid   = io.write.req.valid
  private val w0_setIdx  = io.write.req.bits.vSetIdx
  private val w0_waymask = io.write.req.bits.waymask
  private val w0_entries = io.write.req.bits.entries

  io.write.req.ready := banks.map(_.io.write.req.ready).reduce(_ && _)
  banks.zipWithIndex.foreach { case (b, i) =>
    b.io.write.req.valid        := w0_valid
    b.io.write.req.bits.setIdx  := w0_setIdx
    b.io.write.req.bits.waymask := w0_waymask
    b.io.write.req.bits.entry   := w0_entries(i)
  }
}
