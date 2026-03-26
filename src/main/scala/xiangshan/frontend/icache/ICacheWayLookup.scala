// Copyright (c) 2024 Beijing Institute of Open Source Chip (BOSC)
// Copyright (c) 2020-2024 Institute of Computing Technology, Chinese Academy of Sciences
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
import utility.CircularQueuePtr
import utility.HasCircularQueuePtrHelper
import utility.XSPerfAccumulate
import utility.XSPerfHistogram
import xiangshan.frontend.ftq.BpuFlushInfo
import xiangshan.frontend.ftq.FtqPtr

class ICacheWayLookup(implicit p: Parameters) extends ICacheModule
    with ICacheMissUpdateHelper
    with HasCircularQueuePtrHelper
    with ICacheDataHelper {

  class ICacheWayLookupIO(implicit p: Parameters) extends ICacheBundle {
    val flush:        Bool         = Input(Bool())
    val flushFromBpu: BpuFlushInfo = Input(new BpuFlushInfo)

    val fromPrefetch: DecoupledIO[PrefetchToWayLookupBundle] = Flipped(Decoupled(new PrefetchToWayLookupBundle))
    val toMainPipe:   DecoupledIO[WayLookupToMainPipeBundle] = Decoupled(new WayLookupToMainPipeBundle)

    val update: Valid[MissRespBundle] = Flipped(ValidIO(new MissRespBundle))

    val perf: WayLookupPerfInfo = Output(new WayLookupPerfInfo)
  }

  val io: ICacheWayLookupIO = IO(new ICacheWayLookupIO)

  class ICacheWayLookupPtr extends CircularQueuePtr[ICacheWayLookupPtr](WayLookupSize)
  private object ICacheWayLookupPtr {
    def apply(f: Bool, v: UInt): ICacheWayLookupPtr = {
      val ptr = Wire(new ICacheWayLookupPtr)
      ptr.flag  := f
      ptr.value := v
      ptr
    }
  }

  private val entries  = RegInit(VecInit(Seq.fill(WayLookupSize)(0.U.asTypeOf(new WayLookupEntry))))
  private val readPtr  = RegInit(ICacheWayLookupPtr(false.B, 0.U))
  private val writePtr = RegInit(ICacheWayLookupPtr(false.B, 0.U))

  private val tailFtqIdx = RegInit(0.U.asTypeOf(new FtqPtr))

  private val empty = readPtr === writePtr

  private val numValidEntries = distanceBetween(writePtr, readPtr)
  private val numFreeEntries  = WayLookupSize.U - numValidEntries
  dontTouch(numValidEntries)
  dontTouch(numFreeEntries)

  private val twoPrefetchValid = io.fromPrefetch.bits.wayLookupBundles(1).valid
  private val enqCnt           = Mux(twoPrefetchValid, 2.U, 1.U)
  private val deqCnt           = Mux(io.toMainPipe.bits.req(1).valid, 2.U, 1.U)

  // NOTE: May be unportable, we have bp3 == pf2 now, and WayLookup is written in pf1,
  // so the tailing 0 (already bypassed to if1) or 1 (if1 stall, stored here) entries might be flushed by bp3,
  // therefore, when shouldFlushByStage3, we need to move back writePtr by 0 (empty) or 1.
  // If in future we have bp4 (or even more) flush, this might not be enough.
  private val bpuS3FlushValid = io.flushFromBpu.shouldFlushByStage3(tailFtqIdx, true.B)
  private val bpuS3FlushPtr   = writePtr - 1.U

  when(io.flush) {
    writePtr.value := 0.U
    writePtr.flag  := false.B
  }.elsewhen(bpuS3FlushValid && !empty) {
    writePtr := bpuS3FlushPtr
  }.elsewhen(io.fromPrefetch.fire) {
    writePtr := writePtr + enqCnt
  }

  when(io.flush) {
    readPtr.value := 0.U
    readPtr.flag  := false.B
  }.elsewhen(io.toMainPipe.fire) {
    readPtr := readPtr + deqCnt
  }

  when(io.flush) {
    tailFtqIdx.value := 0.U
    tailFtqIdx.flag  := false.B
  }.elsewhen(io.fromPrefetch.fire) {
    tailFtqIdx := Mux(
      twoPrefetchValid,
      io.fromPrefetch.bits.wayLookupBundles(1).entry.ftqIdx,
      io.fromPrefetch.bits.wayLookupBundles(0).entry.ftqIdx
    )
  }

  // we can store only the first exception encountered, as exceptions must trigger a redirection (and thus a flush)
  private val exceptionEntry = RegInit(0.U.asTypeOf(Valid(new WayLookupExceptionEntry)))
  private val exceptionPtr   = RegInit(ICacheWayLookupPtr(false.B, 0.U))
  private val exceptionHit = VecInit(
    exceptionPtr === readPtr && exceptionEntry.valid,
    exceptionPtr === readPtr + 1.U && exceptionEntry.valid
  )

  when(io.flush || bpuS3FlushValid && exceptionPtr === bpuS3FlushPtr) {
    // When flushed by bp3
    // we don't need to reset exceptionEntry/Ptr to save power
    exceptionEntry.valid := false.B
  }

  /* *** update *** */
  private val entryUpdate = VecInit(entries.map { entry =>
    (0 until PortNumber).map { i =>
      val (updated, newInfo) = updateMetaInfo(
        io.update,
        entry.vSetIdx(i),
        entry.pTag,
        entry.getMetaInfo(i)
      )
      when(updated) {
        entry.updateMetaInfo(i, newInfo)
      }
      updated
    }.reduce(_ || _)
  })
  // if the entry is being updated, we should not read it (i.e. read.valid should be false)
  private val updateStall = entryUpdate(readPtr.value)

  /* *** read *** */
  // if the entry is empty, but there is a valid write, we can bypass it to read port (maybe timing critical)
  private val canBypassOne =
    empty && io.fromPrefetch.valid && !twoPrefetchValid && !exceptionEntry.valid // FIXME
//  private val canBypassTwo =
//    empty && io.fromPrefetch.valid && twoPrefetchValid && !exceptionEntry.valid  // FIXME
  private val canRead = !empty && !updateStall
  io.toMainPipe.valid := canRead || canBypassOne

  // 2-fetch
  private val firstReq  = Wire(new WayLookupFetchReq).fromWayLookupEntry(entries(readPtr.value))
  private val secondReq = Wire(new WayLookupFetchReq).fromWayLookupEntry(entries((readPtr + 1.U).value))

  private val isICacheDataSramReadConflict =
    (0 until DataBanks).map { bankIdx =>
      val (firstReqReadValid, firstReqReadSetIdx, firstReqReadWayMask) = {
        val lineSel     = firstReq.lineSel(bankIdx)
        val readValid   = firstReq.bankSel(lineSel)(bankIdx)
        val readSetIdx  = firstReq.vSetIdx(lineSel)
        val readWayMask = firstReq.wayMask(lineSel)
        (readValid, readSetIdx, readWayMask)
      }
      val (secondReqReadValid, secondReqReadSetIdx, secondReqReadWayMask) = {
        val lineSel     = secondReq.lineSel(bankIdx)
        val readValid   = secondReq.bankSel(lineSel)(bankIdx)
        val readSetIdx  = secondReq.vSetIdx(lineSel)
        val readWayMask = secondReq.wayMask(lineSel)
        (readValid, readSetIdx, readWayMask)
      }

      // single-port SRAM can read only one set
      firstReqReadValid && secondReqReadValid &&
      firstReqReadWayMask === secondReqReadWayMask &&
      firstReqReadSetIdx =/= secondReqReadSetIdx
    }.reduce(_ || _)

//  private val twoFetchValid = numValidEntries >= 2.U &&
//    (firstReq.size +& secondReq.size) <= FetchBlockSize.U &&
//    !isICacheDataSramReadConflict &&
//    firstReq.vPageNumber === secondReq.vPageNumber &&
//    !firstReq.isUncache && !secondReq.isUncache &&
//    !exceptionHit(0) && !exceptionHit(1)

  private val twoFetchValid = false.B

  io.toMainPipe.bits.req := 0.U.asTypeOf(io.toMainPipe.bits.req)
  when(canBypassOne) {
    io.toMainPipe.bits.req(0) := io.fromPrefetch.bits.wayLookupBundles(0)
    io.toMainPipe.bits.req(1) := 0.U.asTypeOf(io.toMainPipe.bits.req(1))
  }.otherwise {
    io.toMainPipe.bits.req(0).valid := true.B
    io.toMainPipe.bits.req(0).entry := entries(readPtr.value)

    io.toMainPipe.bits.req(1).valid := twoFetchValid
    io.toMainPipe.bits.req(1).entry := entries((readPtr + 1.U).value)

    io.toMainPipe.bits.req(0).exceptionEntry := Mux(
      exceptionHit(0),
      exceptionEntry.bits,
      0.U.asTypeOf(new WayLookupExceptionEntry)
    )

    io.toMainPipe.bits.req(1).exceptionEntry := Mux(
      exceptionHit(1),
      exceptionEntry.bits,
      0.U.asTypeOf(new WayLookupExceptionEntry)
    )
  }

  /**
    ******************************************************************************
    * write
    ******************************************************************************
    */
  // stall write if there is an exceptions to save power (i.e. wait for flush)
  // this will stall the prefetch pipe
  io.fromPrefetch.ready := numFreeEntries >= 2.U && !exceptionEntry.valid
  when(io.fromPrefetch.fire) {
    entries(writePtr.value) := io.fromPrefetch.bits.wayLookupBundles(0).entry
    when(twoPrefetchValid) {
      entries(writePtr.value + 1.U) := io.fromPrefetch.bits.wayLookupBundles(1).entry
    }
    when(io.fromPrefetch.bits.wayLookupBundles(0).itlbException.hasException) {
      exceptionEntry.valid := true.B
      exceptionEntry.bits  := io.fromPrefetch.bits.wayLookupBundles(0).exceptionEntry
      exceptionPtr         := writePtr
    }
    // FIXME
  }

  /* *** perf *** */
  // tell ICache top if queue is empty
  io.perf.empty := empty

  // perf counter
  // occupancy
  XSPerfHistogram(
    "occupiedEntryCnt",
    distanceBetween(writePtr, readPtr),
    true.B,
    0,
    WayLookupSize
  )
  XSPerfAccumulate("emptyHasBypass", empty && io.fromPrefetch.valid)
  XSPerfAccumulate("emptyNoBypass", empty && !io.fromPrefetch.valid)
  // exception stall cycles
  XSPerfAccumulate("waitingForExceptionRead", exceptionEntry.valid && !empty)
  XSPerfAccumulate("waitingForExceptionFlush", exceptionEntry.valid && empty)
}
