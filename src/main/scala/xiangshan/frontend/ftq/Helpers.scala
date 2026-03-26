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

package xiangshan.frontend.ftq

import chisel3._
import chisel3.util._
import xiangshan.frontend.icache.ICacheCacheLineHelper
import xiangshan.frontend.icache.ICacheDataHelper

trait TwoPrefetchHelper extends HasFtqParameters with ICacheDataHelper with ICacheCacheLineHelper {
  def getPrefetchReqInfo(entry: FtqEntry): FtqPrefetchReq = {
//    val blockOffset        = entry.startPc(blockOffBits - 1, 0)
//    val blockEndOffsetTemp = blockOffset +& Cat(entry.takenCfiOffset.bits, 0.U(instOffsetBits.W))
//    val blockEndOffset     = blockEndOffsetTemp(blockOffBits - 1, 0)
//    val isCrossLine        = blockEndOffsetTemp(blockOffBits)

    val req = Wire(new FtqPrefetchReq)
    req.startPc        := entry.startPc
    req.nextLineVAddr  := entry.startPc + (CacheLineSize / 8).U
    req.takenCfiOffset := entry.takenCfiOffset
    req.isCrossLine    := isCrossLine(entry.startPc, entry.takenCfiOffset.bits)
//    req.bankMask       := VecInit(getBankSel(blockOffset, blockEndOffset, req.isCrossLine).map(_.asUInt))
    req.vSetIdx     := VecInit(get_idx(entry.startPc), get_idx(req.nextLineVAddr))
    req.vPageNumber := entry.startPc(VAddrBits - 1, PageOffsetWidth)
    req
  }
}
