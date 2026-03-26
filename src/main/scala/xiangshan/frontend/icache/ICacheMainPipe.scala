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
import difftest.DiffRefillEvent
import difftest.DifftestModule
import org.chipsalliance.cde.config.Parameters
import utility.ChiselDB
import utility.DataHoldBypass
import utility.ValidHold
import utility.XSPerfAccumulate
import utility.XSPerfHistogram
import xiangshan.L1CacheErrorInfo
import xiangshan.cache.mmu.Pbmt
import xiangshan.cache.mmu.TlbCmd
import xiangshan.cache.mmu.ValidHoldBypass
import xiangshan.frontend.ExceptionType
import xiangshan.frontend.ftq.BpuFlushInfo
import xiangshan.frontend.ftq.FtqToMainPipeIO

class ICacheMainPipe(implicit p: Parameters) extends ICacheModule
    with ICacheEccHelper
    with ICacheAddrHelper
    with ICacheDataHelper
    with ICacheMissUpdateHelper {

  class ICacheMainPipeIO(implicit p: Parameters) extends ICacheBundle {
    val hartId: UInt = Input(UInt(hartIdLen.W))

    /* *** internal interface *** */
    val dataRead:      DataReadBundle             = new DataReadBundle
    val metaFlush:     MetaFlushBundle            = new MetaFlushBundle
    val replacerTouch: ReplacerTouchBundle        = new ReplacerTouchBundle
    val missReq:       DecoupledIO[MissReqBundle] = DecoupledIO(new MissReqBundle)
    val missResp:      Valid[MissRespBundle]      = Flipped(ValidIO(new MissRespBundle))
    val eccEnable:     Bool                       = Input(Bool())

    val fromWayLookup: DecoupledIO[WayLookupToMainPipeBundle] = Flipped(Decoupled(new WayLookupToMainPipeBundle))

    /* *** outside interface *** */

    // Ftq
    val toFtq:    MainPipeToFtqIO = new MainPipeToFtqIO
    val fromFtq:  FtqToMainPipeIO = Flipped(new FtqToMainPipeIO)
    val flush:    Bool            = Input(Bool())
    val bpuFlush: BpuFlushInfo    = Input(new BpuFlushInfo)
    // Pmp
    val pmp: PmpCheckBundle = new PmpCheckBundle
    // Ifu
    val toIfu: MainPipeToIfuIO = new MainPipeToIfuIO
    // backend/Beu
    val errors: Vec[Valid[L1CacheErrorInfo]] = Output(Vec(PortNumber, ValidIO(new L1CacheErrorInfo)))

    val perf: MainPipePerfInfo = Output(new MainPipePerfInfo)
  }

  val io: ICacheMainPipeIO = IO(new ICacheMainPipeIO)

  /* *** Input/Output port *** */
  private val fromWayLookup      = io.fromWayLookup
  private val toIfu              = io.toIfu
  private val (toData, fromData) = (io.dataRead.req, io.dataRead.resp)
  private val toMetaFlush        = io.metaFlush.req
  private val (toMiss, fromMiss) = (io.missReq, io.missResp)
  private val (toPmp, fromPmp)   = (io.pmp.req, io.pmp.resp)
  private val eccEnable =
    if (ForceMetaEccFail || ForceDataEccFail) true.B else io.eccEnable

  // Statistics on the frequency distribution of FTQ fire interval
  private val cntFtqFireInterval      = RegInit(0.U(32.W))
  private val cntFtqFireIntervalStart = 1
  private val cntFtqFireIntervalEnd   = 300
  cntFtqFireInterval := Mux(fromWayLookup.fire, 1.U, cntFtqFireInterval + 1.U)
  XSPerfHistogram(
    "ftq2icache_fire",
    cntFtqFireInterval,
    fromWayLookup.fire,
    cntFtqFireIntervalStart,
    cntFtqFireIntervalEnd,
    right_strict = true
  )

  /* *** pipeline control signal *** */
  private val s1_ready           = Wire(Bool())
  private val s0_fire, s1_fire   = Wire(Bool())
  private val s0_flush, s1_flush = Wire(Bool())

  /* ICache Stage 0
   * - send req to data SRAM
   * - get waymask and tlb info from wayLookup
   */

  /** s0 control */
  private val s0_valid         = fromWayLookup.valid
  private val s0_req           = VecInit(fromWayLookup.bits.req.map(_.entry)) // TODO
  private val s0_exceptionInfo = VecInit(fromWayLookup.bits.req.map(_.exceptionEntry))
  private val s0_twoFetchValid = fromWayLookup.bits.req(1).valid
  private val s0_ftqIdx        = s0_req(0).ftqIdx

  /**
    ******************************************************************************
    * data SRAM request
    ******************************************************************************
    */
  toData.valid := s0_valid
  toData.bits.zipWithIndex.foreach { case (toData, i) =>
    toData.valid   := (if (i == 0) true.B else s0_twoFetchValid)
    toData.lineSel := s0_req(i).lineSel
    toData.bankSel := s0_req(i).bankSel
    toData.waymask := s0_req(i).wayMask
    toData.vSetIdx := s0_req(i).vSetIdx
  }

  s0_flush := io.flush || io.bpuFlush.shouldFlushByStage3(s0_ftqIdx, s0_valid)

  fromWayLookup.ready := toData.ready && s1_ready && !s0_flush

  s0_fire := fromWayLookup.fire

  /* ICache Stage 1
   * - Pmp check (to be removed)
   * - get Data Sram read responses (latched for pipeline stop)
   * - monitor missUnit response port
   * - Ecc check
   * - send request to Mshr if ICache miss
   * - response to Ifu
   */
  private val s1_valid         = ValidHold(s0_fire, s1_fire, s1_flush)
  private val s1_req           = RegEnable(s0_req, s0_fire)
  private val s1_exceptionInfo = RegEnable(s0_exceptionInfo, s0_fire)
  private val s1_twoFetchValid = RegEnable(s0_twoFetchValid, s0_fire)

  private val s1_ftqIdx = s1_req(0).ftqIdx

  io.toFtq.readIdx(0) := s1_req(0).ftqIdx
  io.toFtq.readIdx(1) := s1_req(0).ftqIdx + 1.U
  io.toFtq.readIdx(2) := s1_req(1).ftqIdx + 1.U

  when(s1_fire && s1_twoFetchValid) {
    assert((s1_req(0).ftqIdx + 1.U) === s1_req(1).ftqIdx)
  }

  private val s1_firstReqStartVAddr     = io.fromFtq.entries(0).startPc
  private val s1_firstReqTakenCfiOffset = io.fromFtq.entries(0).takenCfiOffset
  private val s1_firstReqTarget         = io.fromFtq.entries(1).startPc

  private val s1_secondReqStartVAddr     = io.fromFtq.entries(1).startPc
  private val s1_secondReqTakenCfiOffset = io.fromFtq.entries(1).takenCfiOffset
  private val s1_secondReqTarget         = io.fromFtq.entries(2).startPc

  when(s1_fire) {
    assert(s1_firstReqStartVAddr === RegEnable(io.fromWayLookup.bits.req(0).entry.startVAddr, s0_fire))
  }

  private val s1_offset = VecInit(
    s1_firstReqStartVAddr(blockOffBits - 1, 0),
    s1_secondReqStartVAddr(blockOffBits - 1, 0)
  )

  /* *******************************************************************
   * Receive data from sram and mshr
   * ******************************************************************* */
  // sram: valid when RegNext(s0_fire)
  private val s1_sramHits = VecInit(
    VecInit(s1_req(0).wayMask.map(_.orR)),
    VecInit(s1_req(1).wayMask.map(_.orR))
  )
  private val s1_sramDatas = fromData.map(_.datas)
  private val s1_sramCodes = fromData.map(_.codes)
  private val s1_sramValid = VecInit(
    VecInit(RegNext(s0_fire), RegNext(s0_fire) && s1_req(0).isCrossLine),
    VecInit(RegNext(s0_fire) && s1_twoFetchValid, RegNext(s0_fire) && s1_twoFetchValid && s1_req(1).isCrossLine)
  )
  private val s1_bankSramValid = VecInit(
    getBankValid(s1_sramValid(0), s1_offset(0)),
    getBankValid(s1_sramValid(1), s1_offset(1))
  )
  dontTouch(s1_bankSramValid)

  // mshr: valid when fromMiss.valid
  private val s1_mshrValid = VecInit(
    checkMshrHitVec(
      fromMiss,
      s1_req(0).vSetIdx,
      s1_req(0).pTag,
      VecInit(s1_valid, s1_valid && s1_req(0).isCrossLine),
      allowCorrupt = true // we also need to update registers when fromMiss.bits.corrupt
    ),
    checkMshrHitVec(
      fromMiss,
      s1_req(1).vSetIdx,
      s1_req(1).pTag,
      VecInit(s1_valid && s1_twoFetchValid, s1_valid && s1_twoFetchValid && s1_req(1).isCrossLine),
      allowCorrupt = true // we also need to update registers when fromMiss.bits.corrupt
    )
  )

  private val s1_bankMshrValid = VecInit(
    getBankValid(s1_mshrValid(0), s1_offset(0)),
    getBankValid(s1_mshrValid(1), s1_offset(1))
  )
  private val s1_mshrDatas = fromMiss.bits.data.asTypeOf(Vec(DataBanks, UInt(ICacheDataBits.W)))

  // select maybeRvc
  private val s1_sramMaybeRvcMap = VecInit(
    s1_req(0).maybeRvcMap.asTypeOf(Vec(PortNumber, Vec(DataBanks, UInt(MaxInstNumPerBank.W)))),
    s1_req(1).maybeRvcMap.asTypeOf(Vec(PortNumber, Vec(DataBanks, UInt(MaxInstNumPerBank.W))))
  )

  private val s1_mshrMaybeRvcMap =
    fromMiss.bits.maybeRvcMap.asTypeOf(Vec(DataBanks, UInt(MaxInstNumPerBank.W)))

  private val s1_hits = VecInit(
    VecInit((0 until PortNumber).map { i =>
      DataHoldBypass(
        s1_mshrValid(0)(i) || s1_sramHits(0)(i),
        s1_mshrValid(0)(i) || s1_sramValid(0)(i)
      )
    }),
    VecInit((0 until PortNumber).map { i =>
      DataHoldBypass(
        s1_mshrValid(1)(i) || s1_sramHits(1)(i),
        s1_mshrValid(1)(i) || s1_sramValid(1)(i)
      )
    })
  )

  dontTouch(s1_hits)

  private val s1_datas = VecInit(
    VecInit((0 until DataBanks).map { i =>
      DataHoldBypass(
        Mux(s1_bankMshrValid(0)(i), s1_mshrDatas(i), s1_sramDatas(0)(i)),
        s1_bankMshrValid(0)(i) || s1_bankSramValid(0)(i)
      )
    }),
    VecInit((0 until DataBanks).map { i =>
      DataHoldBypass(
        Mux(s1_bankMshrValid(1)(i), s1_mshrDatas(i), s1_sramDatas(1)(i)),
        s1_bankMshrValid(1)(i) || s1_bankSramValid(1)(i)
      )
    })
  )

  private val s1_maybeRvcMap = VecInit(
    VecInit((0 until DataBanks).map { i =>
      DataHoldBypass(
        Mux(
          s1_bankMshrValid(0)(i),
          s1_mshrMaybeRvcMap(i),
          Mux(getLineSel(s1_offset(0))(i), s1_sramMaybeRvcMap(0)(1)(i), s1_sramMaybeRvcMap(0)(0)(i))
        ),
        s1_bankMshrValid(0)(i) || s1_bankSramValid(0)(i)
      )
    }),
    VecInit((0 until DataBanks).map { i =>
      DataHoldBypass(
        Mux(
          s1_bankMshrValid(1)(i),
          s1_mshrMaybeRvcMap(i),
          Mux(getLineSel(s1_offset(1))(i), s1_sramMaybeRvcMap(1)(1)(i), s1_sramMaybeRvcMap(1)(0)(i))
        ),
        s1_bankMshrValid(1)(i) || s1_bankSramValid(1)(i)
      )
    })
  )

  private val s1_tlCorrupt = VecInit(
    VecInit((0 until PortNumber).map { i =>
      DataHoldBypass(
        s1_mshrValid(0)(i) && fromMiss.bits.corrupt,
        s1_mshrValid(0)(i) || s1_sramValid(0)(i)
      )
    }),
    VecInit((0 until PortNumber).map { i =>
      DataHoldBypass(
        s1_mshrValid(1)(i) && fromMiss.bits.corrupt,
        s1_mshrValid(1)(i) || s1_sramValid(1)(i)
      )
    })
  )

  private val s1_tlDenied = VecInit(
    VecInit((0 until PortNumber).map { i =>
      DataHoldBypass(
        s1_mshrValid(0)(i) && fromMiss.bits.denied,
        s1_mshrValid(0)(i) || s1_sramValid(0)(i)
      )
    }),
    VecInit((0 until PortNumber).map { i =>
      DataHoldBypass(
        s1_mshrValid(1)(i) && fromMiss.bits.denied,
        s1_mshrValid(1)(i) || s1_sramValid(1)(i)
      )
    })
  )

  /* *** Update replacer *** */
  (0 until PortNumber).foreach { i =>
    io.replacerTouch.req(i).bits.vSetIdx := s1_req(0).vSetIdx(i)           // FIXME
    io.replacerTouch.req(i).bits.way     := OHToUInt(s1_req(0).wayMask(i)) // FIXME
  }
  io.replacerTouch.req(0).valid := RegNext(s0_fire) && s1_sramHits(0)(0)                          // FIXME
  io.replacerTouch.req(1).valid := RegNext(s0_fire) && s1_sramHits(0)(1) && s1_req(0).isCrossLine // FIXME

  /* *** PMP check (to be removed) *** */
  // if itlb has exception, pAddr can be invalid, therefore pmp check can be skipped do not do this now for timing
  toPmp.valid     := s1_valid // && !ExceptionType.hasException(s1_itlbException(i))
  toPmp.bits.addr := getPAddrFromPTag(s1_firstReqStartVAddr, s1_req(0).pTag).toUInt
  toPmp.bits.size := 3.U
  toPmp.bits.cmd  := TlbCmd.exec
  private val s1_pmpException = ExceptionType.fromPmpResp(fromPmp)
  private val s1_pmpMmio      = fromPmp.mmio

  // merge s1 itlb/pmp exceptions, itlb has the highest priority, pmp next, note this `||` is overloaded
  private val s1_exception = s1_exceptionInfo(0).itlbException || s1_pmpException

  /* *** Ecc check *** */
  private val s1_metaCorrupt =
    checkMetaEcc(
      VecInit(s1_req(0).maybeRvcMap.map(rvc => ICacheMetadata(s1_req(0).pTag, rvc))),
      s1_req(0).metaCodes,
      s1_req(0).wayMask,
      eccEnable,
      s1_req(0).isCrossLine
    )

  // valid only when RegNext(s0_fire)
  // check data error
  private val s1_dataCorrupt = checkDataEcc(
    s1_sramDatas(0),
    s1_sramCodes(0),
    eccEnable,
    getBankSel(s1_offset(0), s1_valid, s1_req(0).isCrossLine),
    s1_bankSramValid(0),
    s1_sramHits(0)
  )

  /* NOTE: if !s1_doubleline:
   * - s1_meta_corrupt(1) should be false.B (as waymask(1) is invalid, and meta ecc is not checked)
   * - s1_data_corrupt(1) should also be false.B, as getLineSel() should not select line(1)
   * so we don't need to check s2_doubleline in the following io.errors and toMetaFlush ports
   * we add a sanity check to make sure the above assumption holds
   */
  assert(
    !(!s1_req(0).isCrossLine && (s1_metaCorrupt(1) || s1_dataCorrupt(1))),
    "meta or data corrupt detected on line 1 but s2_doubleline is false.B"
  )

  private val s1_vAddr = VecInit(
    VecInit(
      s1_firstReqStartVAddr,
      s1_firstReqStartVAddr + 64.U
    ),
    VecInit(
      s1_secondReqStartVAddr,
      s1_secondReqStartVAddr + 64.U
    )
  )

  // send errors to top
  // TODO: support RERI spec standard interface
  (0 until PortNumber).foreach { i =>
    io.errors(i).valid              := (s1_metaCorrupt(i) || s1_dataCorrupt(i)) && RegNext(s0_fire)
    io.errors(i).bits.report_to_beu := (s1_metaCorrupt(i) || s1_dataCorrupt(i)) && RegNext(s0_fire)
    io.errors(i).bits.paddr         := getPAddrFromPTag(s1_vAddr(0)(i), s1_req(0).pTag(0)).toUInt // FIXME
    io.errors(i).bits.source        := DontCare
    io.errors(i).bits.source.tag    := s1_metaCorrupt(i)
    io.errors(i).bits.source.data   := s1_dataCorrupt(i)
    io.errors(i).bits.source.l2     := false.B
    io.errors(i).bits.opType        := DontCare
    io.errors(i).bits.opType.fetch  := true.B
  }

  // If EnableCorruptRefetch, flush metaArray to prepare for re-fetch
  toMetaFlush.zipWithIndex.foreach { case (flush, i) =>
    if (EnableCorruptRefetch) {
      flush.valid        := (s1_metaCorrupt(i) || s1_dataCorrupt(i)) && RegNext(s0_fire)
      flush.bits.vSetIdx := s1_req(0).vSetIdx(i) // FIXME
      // if is meta corrupt, clear all way (since waymask may be unreliable)
      // if is data corrupt, only clear the way that has error
      flush.bits.waymask := Mux(s1_metaCorrupt(i), Fill(nWays, true.B), s1_req(0).wayMask(i))
    } else {
      flush.valid := false.B
      flush.bits  := DontCare
    }
  }

  // PERF: count the number of data parity errors
  XSPerfAccumulate("data_corrupt_0", s1_dataCorrupt(0) && RegNext(s0_fire))
  XSPerfAccumulate("data_corrupt_1", s1_dataCorrupt(1) && RegNext(s0_fire))
  XSPerfAccumulate("meta_corrupt_0", s1_metaCorrupt(0) && RegNext(s0_fire))
  XSPerfAccumulate("meta_corrupt_1", s1_metaCorrupt(1) && RegNext(s0_fire))

  // If enable CorruptRefetch, set s1_shouldFetch flag according to ecc check result, otherwise always false
  private val s1_corruptRefetch = VecInit((0 until PortNumber).map { i =>
    if (EnableCorruptRefetch)
      ValidHoldBypass(
        (s1_metaCorrupt(i) || s1_dataCorrupt(i)) && RegNext(s0_fire),
        s1_mshrValid(0)(i), // clear re-fetch flag when re-fetched from mshr
        s1_flush
      )
    else
      false.B
  })

  /* *** Fetch when miss or corrupt *** */
  // do not fetch if is mmio
  private val s1_isMmio = s1_pmpMmio || Pbmt.isUncache(s1_req(0).itlbPbmt)

  private val s1_shouldFetch = VecInit(Seq(
    VecInit((0 until PortNumber).map { i =>
      !s1_hits(0)(i) &&
      (if (i == 0) true.B else s1_req(0).isCrossLine) &&
      s1_exception.isNone && !s1_isMmio
    }),
    VecInit((0 until PortNumber).map { i =>
      !s1_hits(1)(i) &&
      (if (i == 0) s1_twoFetchValid else s1_twoFetchValid && s1_req(1).isCrossLine) &&
      s1_exception.isNone && !s1_isMmio
    })
  ).flatten)

  dontTouch(s1_shouldFetch)

  private val toMissArbiter = Module(new Arbiter(new MissReqBundle, MaxFetchLineNum))

  // To avoid sending duplicate requests.
  private val s1_hasSend = VecInit((0 until MaxFetchLineNum).map { i =>
    ValidHold(
      toMissArbiter.io.in(i).fire,
      s1_fire,
      s1_flush
    )
  })

  // two blocks have the same pTag, because they are in same page
  private val s1_pTag = s1_req(0).pTag

  private val s1_vSetIdx = VecInit(
    s1_req(0).vSetIdx(0),
    s1_req(0).vSetIdx(1),
    s1_req(1).vSetIdx(0),
    s1_req(1).vSetIdx(1)
  )

  (0 until MaxFetchLineNum).foreach { i =>
    toMissArbiter.io.in(i).valid         := s1_valid && s1_shouldFetch(i) && !s1_hasSend(i) && !s1_flush
    toMissArbiter.io.in(i).bits.blkPAddr := getBlkAddrFromPTag(VecInit(s1_vAddr.flatten)(i), s1_pTag(i))
    toMissArbiter.io.in(i).bits.vSetIdx  := s1_vSetIdx(i)
  }
  toMiss <> toMissArbiter.io.out

  XSPerfAccumulate("to_missUnit_stall", toMiss.valid && !toMiss.ready)

  private val s1_fetchFinish = !s1_shouldFetch.reduce(_ || _)

  private val s1_portValid = VecInit(
    true.B,
    s1_req(0).isCrossLine,
    s1_twoFetchValid,
    s1_twoFetchValid && s1_req(1).isCrossLine
  )

  // also raise af if l2 corrupt is detected
  private val s1_tlException =
    (s1_tlCorrupt.flatten zip s1_tlDenied.flatten).zipWithIndex.map { case ((corrupt, denied), i) =>
      val portValid   = s1_portValid(i)
      val realCorrupt = corrupt && portValid
      val realDenied  = denied && portValid
      val canAssert   = s1_valid && portValid
      ExceptionType.fromTileLink(realCorrupt, realDenied, canAssert)
    }.reduce(_ || _)

  // If EnableCorruptRefetch, no need to raise exception as it's been auto-recovered by re-fetching from L2
  // otherwise, raise Hardware Error Exception
  private val s1_eccException =
    if (EnableCorruptRefetch)
      ExceptionType.None
    else
      ExceptionType.fromEcc(s1_metaCorrupt.reduce(_ || _) || s1_dataCorrupt.reduce(_ || _), s1_valid)

  // merge all exceptions, itlb/pmp has the highest priority, then l2/ecc
  private val s1_exceptionOut = s1_exception || s1_tlException || s1_eccException

  /* *** send response to IFU *** */
  toIfu.req.valid                      := s1_fire
  toIfu.req.bits(0).valid              := true.B
  toIfu.req.bits(0).startVAddr         := s1_firstReqStartVAddr
  toIfu.req.bits(0).target             := s1_firstReqTarget
  toIfu.req.bits(0).ftqIdx             := s1_req(0).ftqIdx
  toIfu.req.bits(0).takenCfiOffset     := s1_firstReqTakenCfiOffset
  toIfu.req.bits(0).isCrossLine        := s1_req(0).isCrossLine
  toIfu.req.bits(0).data               := s1_datas(0).asUInt
  toIfu.req.bits(0).maybeRvcMap        := s1_maybeRvcMap(0).asUInt
  toIfu.req.bits(0).pAddr              := getPAddrFromPTag(s1_firstReqStartVAddr, s1_pTag)
  toIfu.req.bits(0).exception          := s1_exceptionOut
  toIfu.req.bits(0).pmpMmio            := s1_pmpMmio
  toIfu.req.bits(0).itlbPbmt           := s1_req(0).itlbPbmt
  toIfu.req.bits(0).isBackendException := s1_req(0).isBackendException
  toIfu.req.bits(0).gpAddr             := s1_exceptionInfo(0).gpAddr // valid only for the first gpf
  toIfu.req.bits(0).isForVSnonLeafPTE  := s1_exceptionInfo(0).isForVSnonLeafPTE

  toIfu.req.bits(1).valid              := s1_twoFetchValid
  toIfu.req.bits(1).startVAddr         := s1_secondReqStartVAddr
  toIfu.req.bits(1).target             := s1_secondReqTarget
  toIfu.req.bits(1).ftqIdx             := s1_req(1).ftqIdx
  toIfu.req.bits(1).takenCfiOffset     := s1_secondReqTakenCfiOffset
  toIfu.req.bits(1).isCrossLine        := s1_req(1).isCrossLine
  toIfu.req.bits(1).data               := s1_datas(1).asUInt
  toIfu.req.bits(1).maybeRvcMap        := s1_maybeRvcMap(1).asUInt
  toIfu.req.bits(1).pAddr              := getPAddrFromPTag(s1_secondReqStartVAddr, s1_pTag)
  toIfu.req.bits(1).exception          := s1_exceptionOut
  toIfu.req.bits(1).pmpMmio            := s1_pmpMmio
  toIfu.req.bits(1).itlbPbmt           := s1_req(1).itlbPbmt
  toIfu.req.bits(1).isBackendException := s1_req(1).isBackendException
  toIfu.req.bits(1).gpAddr             := s1_exceptionInfo(1).gpAddr // valid only for the second gpf
  toIfu.req.bits(1).isForVSnonLeafPTE  := s1_exceptionInfo(1).isForVSnonLeafPTE

  s1_flush := io.flush || io.bpuFlush.shouldFlushByStage3(s1_ftqIdx, s1_valid)
  s1_ready := s1_fetchFinish || !s1_valid
  s1_fire  := s1_valid && s1_fetchFinish && !s1_flush

  /* *** perf *** */
  // when fired, tell ifu raw hit state of each cache line
  // NOTE: we cannot use s2_hits, it will be reset when refilled from L2
  private val s1_rawHits = s1_sramHits(0) // FIXME
  io.perf.rawHits := s1_rawHits
  // tell ICache top when handling miss
  io.perf.pendingMiss := s1_valid && !s1_fetchFinish

  XSPerfAccumulate("stallCycles_fetch_icacheMain", !s1_fire)
  XSPerfAccumulate("stallCycles_fetch_icacheMain_prefetch", s0_valid && !fromWayLookup.valid)
  XSPerfAccumulate("stallCycles_fetch_icacheMain_dataArray", s0_valid && !toData.ready)
  XSPerfAccumulate("stallCycles_fetch_icacheMain_missUnit", s1_valid && !s1_fetchFinish)

  private class AccessTrace extends Bundle {
    val vAddr:      UInt      = UInt(VAddrBits.W)
    val pAddr:      UInt      = UInt(PAddrBits.W)
    val wayMask:    Vec[UInt] = Vec(PortNumber, UInt(nWays.W))
    val crossLine:  Bool      = Bool()
    val waitRefill: UInt      = UInt(XLEN.W)
    val rawHits:    Vec[Bool] = Vec(PortNumber, Bool())

    val exception: ExceptionType = new ExceptionType
    val pmpMmio:   Bool          = Bool()
    val itlbPbmt:  UInt          = UInt(Pbmt.width.W)
  }

  private val perf_waitRefill = RegInit(0.U(XLEN.W))
  when(s1_valid && !s1_fetchFinish) {
    perf_waitRefill := perf_waitRefill + 1.U
  }.elsewhen(s1_fetchFinish || s1_flush) {
    perf_waitRefill := 0.U
  }

  private val accessTrace = Wire(new AccessTrace)
  accessTrace.vAddr      := s1_vAddr(0).head.toUInt
  accessTrace.pAddr      := getPAddrFromPTag(s1_vAddr(0).head, s1_pTag).toUInt
  accessTrace.wayMask    := s1_req(0).wayMask
  accessTrace.crossLine  := s1_req(0).isCrossLine
  accessTrace.waitRefill := perf_waitRefill
  accessTrace.exception  := s1_exceptionOut
  accessTrace.pmpMmio    := s1_pmpMmio
  accessTrace.itlbPbmt   := s1_req(0).itlbPbmt
  accessTrace.rawHits    := s1_rawHits

  private val accessTable = ChiselDB.createTable("ICacheAccessTable", new AccessTrace, EnableTrace)
  accessTable.log(
    data = accessTrace,
    en = s1_fire,
    clock = clock,
    reset = reset
  )

  /* *** difftest refill check *** */
//  if (env.EnableDifftest) {
//    val bankSel = getBankSel(s1_offset(0), s1_blkEndOffset, s1_fetchReq(0).isCrossLine)
//
//    // do difftest for each fetched cache line
//    s1_vAddr(0).zipWithIndex.foreach { case (va, i) =>
//      val difftest = DifftestModule(new DiffRefillEvent, dontCare = true)
//      difftest.coreid := io.hartId
//      difftest.index  := (3 + i).U // magic number 3/4: ICache MainPipe refill test
//
//      difftest.valid := false.B
////      difftest.valid := s1_fire && !(
////        toIfu.bits.exception.hasException ||
////          toIfu.bits.pmpMmio ||
////          Pbmt.isUncache(toIfu.bits.itlbPbmt)
////      )
//      difftest.addr := Cat(getBlkAddrFromPTag(va, s1_pTag(0)), 0.U(blockOffBits.W))
//      difftest.data := s1_datas.asTypeOf(difftest.data)
//      // NOTE: each mask bit controls (512bit / difftest.mask.getWidth) (currently 64bit) comparison
//      // this only works for DataBanks <= difftest.mask.getWidth (and isPow2)
//      difftest.mask := VecInit((0 until difftest.mask.getWidth).map { j =>
//        // the i-th mask locates in (i / (difftest.mask.getWidth / DataBanks)) bank
//        bankSel(i)(j / (difftest.mask.getWidth / DataBanks))
//      }).asUInt
//    }
//  }
}
