// See LICENSE.SiFive for license details.

package freechips.rocketchip.devices.debug

import chisel3._
import chisel3.util._

import org.chipsalliance.cde.config._
import freechips.rocketchip.jtag._
import freechips.rocketchip.util.property


case class JtagDTMConfig (
  idcodeVersion    : Int,      // chosen by manuf.
  idcodePartNum    : Int,      // Chosen by manuf.
  idcodeManufId    : Int,      // Assigned by JEDEC
  // Note: the actual fields are passed in through wires.
  // Do not forget to wire up io.jtag_mfr_id through your top-level to set the
  // mfr_id for this core.
  // If you wish to use this field in the config, you can obtain it along
  // the lines of p(JtagDTMKey).idcodeManufId.U(11.W).
  debugIdleCycles  : Int)

case object JtagDTMKey extends Field[JtagDTMConfig](new JtagDTMKeyDefault())

class JtagDTMKeyDefault extends JtagDTMConfig(
  idcodeVersion = 0,
  idcodePartNum = 0,
  idcodeManufId = 0,
  debugIdleCycles = 5) // Reasonable guess for synchronization.

object dtmJTAGAddrs {
  def IDCODE       = 0x1
  def DTM_INFO     = 0x10
  def DMI_ACCESS = 0x11
}

class DMIAccessUpdate(addrBits: Int) extends Bundle {
  val addr = UInt(addrBits.W)
  val data = UInt(DMIConsts.dmiDataSize.W)
  val op = UInt(DMIConsts.dmiOpSize.W)

}

class DMIAccessCapture(addrBits: Int) extends Bundle {
  val addr = UInt(addrBits.W)
  val data = UInt(DMIConsts.dmiDataSize.W)
  val resp = UInt(DMIConsts.dmiRespSize.W)


}

class DTMInfo extends Bundle {
  val reserved1 = UInt(15.W)
  val dmireset = Bool()
  val reserved0 = UInt(1.W)
  val dmiIdleCycles = UInt(3.W)
  val dmiStatus = UInt(2.W)
  val debugAddrBits = UInt(6.W)
  val debugVersion = UInt(4.W)
}

/** A wrapper around JTAG providing a reset signal and manufacturer id. */
class SystemJTAGIO extends Bundle {
  val jtag = Flipped(new JTAGIO(hasTRSTn = false))
  val reset = Input(AsyncReset())
  val mfr_id = Input(UInt(11.W))
  val part_number = Input(UInt(16.W))
  val version = Input(UInt(4.W))
}

// Use the Chisel Name macro due to the bulk of this being inside a withClockAndReset block
class DebugTransportModuleJTAG(debugAddrBits: Int, c: JtagDTMConfig)
  (implicit val p: Parameters) extends RawModule  {

  val io = IO(new Bundle {
    val jtag_clock = Input(Clock())
    val jtag_reset = Input(Reset()) // This is internally converted to AsyncReset.
                                    // We'd prefer to call this AsyncReset, but that's a fairly
                                    // invasive API change.
    val dmi = new DMIIO()(p)
    val jtag = Flipped(new JTAGIO(hasTRSTn = false)) // TODO: re-use SystemJTAGIO here?
    val jtag_mfr_id = Input(UInt(11.W))
    val jtag_part_number = Input(UInt(16.W))
    val jtag_version = Input(UInt(4.W))
  })
  val rf_reset = IO(Input(Reset()))    // RF transform

  withClockAndReset(io.jtag_clock, io.jtag_reset.asAsyncReset) {

  //--------------------------------------------------------
  // Reg and Wire Declarations

  val dtmInfo = Wire(new DTMInfo)

  val requestInFlight = RegInit(false.B)
  val discardResponse = RegInit(false.B)
  val responsePending = RegInit(false.B)
  val responseReg = Reg(new DMIResp)
  val stickyBusyReg = RegInit(false.B)
  val stickyNonzeroRespReg = RegInit(false.B)
  val tapReset = Wire(Bool())

  val dmiReqReg  = Reg(new DMIReq(debugAddrBits))
  val dmiReqValidReg = RegInit(false.B)

  val jtagFailed = 2.U(2.W)
  val jtagBusy = 3.U(2.W)

  //--------------------------------------------------------
  // DTM Info Chain Declaration

  dtmInfo.debugVersion  := 1.U // This implements version 1 of the spec.
  dtmInfo.debugAddrBits := debugAddrBits.U
  dtmInfo.dmiStatus     := Mux(stickyBusyReg, jtagBusy, Mux(stickyNonzeroRespReg, jtagFailed, 0.U))
  dtmInfo.dmiIdleCycles := c.debugIdleCycles.U
  dtmInfo.reserved0     := 0.U
  dtmInfo.dmireset      := false.B // This is write-only
  dtmInfo.reserved1     := 0.U

  val dtmInfoChain = Module (CaptureUpdateChain(gen = new DTMInfo()))
  dtmInfoChain.io.capture.bits := dtmInfo

  //--------------------------------------------------------
  // Debug Access Chain Declaration

   val dmiAccessChain = Module(CaptureUpdateChain(genCapture = new DMIAccessCapture(debugAddrBits),
     genUpdate = new DMIAccessUpdate(debugAddrBits)))

  //--------------------------------------------------------
  // Debug Access Support

  val liveResponse = io.dmi.resp.valid && !discardResponse && !tapReset
  val responseAvailable = responsePending || liveResponse
  val response = Mux(responsePending, responseReg, io.dmi.resp.bits)
  val busy = stickyBusyReg || discardResponse || ((dmiReqValidReg || requestInFlight) && !responseAvailable)
  val failed = stickyNonzeroRespReg || (responseAvailable && response.resp =/= DMIConsts.dmi_RESP_SUCCESS)
  val captureResponse = dmiAccessChain.io.capture.capture && !busy && responseAvailable

  // Accept both read and write responses as soon as there is room. A response
  // arriving on Capture-DR can bypass the buffer, including a zero-latency reply.
  io.dmi.resp.ready := !responsePending
  when (io.dmi.resp.fire) {
    requestInFlight := false.B
    discardResponse := false.B
    when (liveResponse && !captureResponse) {
      responseReg := io.dmi.resp.bits
      responsePending := true.B
    }
  }.elsewhen (io.dmi.req.fire) {
    requestInFlight := true.B
  }
  when (captureResponse) {
    responsePending := false.B
  }

  when (dmiAccessChain.io.capture.capture) {
    stickyBusyReg := busy
    when (!busy && failed) {
      stickyNonzeroRespReg := true.B
    }
  }
  when (dtmInfoChain.io.update.valid && dtmInfoChain.io.update.bits.dmireset) {
    stickyNonzeroRespReg := false.B
    stickyBusyReg := false.B
  }

  property.cover(failed, "Should see a non-zero response (e.g. when accessing most DM registers when dmactive=0)")
  property.cover(stickyNonzeroRespReg, "Should see a sticky non-zero response (e.g. when accessing most DM registers when dmactive=0)")

  dmiAccessChain.io.capture.bits.addr := Mux(!busy && responseAvailable, dmiReqReg.addr, 0.U)
  dmiAccessChain.io.capture.bits.data := Mux(!busy && responseAvailable, response.data, 0.U)
  dmiAccessChain.io.capture.bits.resp := Mux(busy, jtagBusy, Mux(failed, jtagFailed, 0.U))

  //--------------------------------------------------------
  // Drive Ready Valid Interface

  val dmiReqValidCheck = WireInit(false.B)
  assert(!(dmiReqValidCheck && io.dmi.req.fire), "Conflicting updates for dmiReqValidReg, should not happen.");

  val requestOp = dmiAccessChain.io.update.bits.op
  when (dmiAccessChain.io.update.valid && !stickyBusyReg && !stickyNonzeroRespReg) {
    when (requestOp === DMIConsts.dmi_OP_READ || requestOp === DMIConsts.dmi_OP_WRITE) {
      dmiReqReg := dmiAccessChain.io.update.bits
      dmiReqValidReg := true.B
      dmiReqValidCheck := true.B
    }.elsewhen (requestOp =/= DMIConsts.dmi_OP_NONE) {
      // Report the reserved operation through JTAG without sending a DMI request.
      stickyNonzeroRespReg := true.B
    }
  }

  when (io.dmi.req.fire) {
    dmiReqValidReg := false.B
  }

  // incorrect operation - not enough time was spent in JTAG Idle state after DMI Write
  property.cover(dmiReqReg.op === DMIConsts.dmi_OP_WRITE & dmiAccessChain.io.capture.capture & busy, "Not enough Idle after DMI Write");
  // correct operation - enough time was spent in JTAG Idle state after DMI Write
  property.cover(dmiReqReg.op === DMIConsts.dmi_OP_WRITE & dmiAccessChain.io.capture.capture & !busy, "Enough Idle after DMI Write");

  // incorrect operation - not enough time was spent in JTAG Idle state after DMI Read
  property.cover(dmiReqReg.op === DMIConsts.dmi_OP_READ & dmiAccessChain.io.capture.capture & busy, "Not enough Idle after DMI Read");
  // correct operation - enough time was spent in JTAG Idle state after DMI Read
  property.cover(dmiReqReg.op === DMIConsts.dmi_OP_READ & dmiAccessChain.io.capture.capture & !busy, "Enough Idle after DMI Read");

  io.dmi.req.valid := dmiReqValidReg && !tapReset

  // This is a name-based, not type-based assignment. Do these still work?
  io.dmi.req.bits := dmiReqReg

  //--------------------------------------------------------
  // Actual JTAG TAP
  val idcode = WireInit(0.U.asTypeOf(new JTAGIdcodeBundle()))
  idcode.always1    := 1.U
  idcode.version    := io.jtag_version
  idcode.partNumber := io.jtag_part_number
  idcode.mfrId      := io.jtag_mfr_id

  val tapIO = JtagTapGenerator(irLength = 5,
    instructions = Map(
      dtmJTAGAddrs.DMI_ACCESS -> dmiAccessChain,
      dtmJTAGAddrs.DTM_INFO   -> dtmInfoChain),
    icode = Some(dtmJTAGAddrs.IDCODE)
  )

  tapIO.idcode.get := idcode
  tapIO.jtag <> io.jtag

  tapIO.control.jtag_reset := io.jtag_reset.asAsyncReset

  //--------------------------------------------------------
  // TAP reset cancels the scan-side transaction. Keep the downstream request
  // in flight until its response can be drained and discarded.

  tapReset := tapIO.output.tapIsInTestLogicReset
  when (tapReset) {
    responsePending := false.B
    discardResponse := requestInFlight && !io.dmi.resp.fire
    stickyBusyReg := false.B
    stickyNonzeroRespReg := false.B
    dmiReqValidReg := false.B
  }

}}
