package EcoBridgeTb;

import BridgeCfg::*;
import StmtFSM::*;
import ConfigReg::*;
import RegIf::*;
import Bus::*;
import Apb4::*;
import Axi4Lite::*;
import Wishbone::*;
import Obi::*;
import Regbus::*;
import LiteCsr::*;
import Avalon::*;
import BusChecks::*;
import Bridge::*;

module mkEcoRegDev#(Bit#(DW) seed)(RegIf#(AW, DW));
  Reg#(Bit#(DW)) v <- mkReg(seed);
  method ActionValue#(RegRsp#(DW)) access(RegReq#(AW, DW) r);
    Bool er = (r.addr == 'h0C);
    if (r.write && !er && r.addr == 'h04)
      v <= applyStrb(v, r.wdata, r.wstrb);
    return RegRsp { rdata: er ? 0 : v, err: er };
  endmethod
endmodule

(* synthesize *)
module mkEcoBridgeTb(Empty);
  RegIf#(AW, DW) devReg  <- mkEcoRegDev(0);
  RegIf#(AW, DW) devObi  <- mkEcoRegDev(0);
  RegIf#(AW, DW) devAxi  <- mkEcoRegDev(0);
  RegIf#(AW, DW) devCsr  <- mkEcoRegDev(0);

  RegbusSlavePins#(AW, DW)   regSl  <- mkRegbusBind(devReg);
  ObiSlavePins#(AW, DW)      obiSl  <- mkObiBind(devObi);
  Axi4LiteSlavePins#(AW, DW) axiSl  <- mkAxi4LiteBind(devAxi);
  LiteCsrSlavePins#(AW, DW)  csrSl  <- mkLiteCsrBind(devCsr);

  ObiToRegbus#(AW, DW)    obi2reg  <- mkObiToRegbus;
  Axi4LiteToObi#(AW, DW)  axi2obi  <- mkAxi4LiteToObi;
  AvmmToAxi4Lite#(AW, DW) avmm2axi <- mkAvmmToAxi4Lite;
  Apb4ToLiteCsr#(AW, DW)  apb2csr  <- mkApb4ToLiteCsr;

  RegTarget#(AW, DW) tObi  <- adopt(obi2reg.obi);
  RegTarget#(AW, DW) tAxi  <- adopt(axi2obi.axi);
  RegTarget#(AW, DW) tAvmm <- adopt(avmm2axi.avmm);
  RegTarget#(AW, DW) tApb  <- adopt(apb2csr.apb);

  ObiMonitorIfc#(AW) obiMon <- mkObiMonitor;

  // Wire bridge downstreams to device pins
  rule wireRegDown;
    regSl.req(obi2reg.regbus.valid, obi2reg.regbus.write, obi2reg.regbus.addr,
              obi2reg.regbus.wdata, obi2reg.regbus.wstrb);
  endrule
  rule wireRegUp;
    obi2reg.regbus.rsp(regSl.ready, regSl.rdata, regSl.error);
  endrule

  rule wireObiDown;
    obiSl.req_in(axi2obi.obi.req, axi2obi.obi.we, axi2obi.obi.be,
                 axi2obi.obi.addr, axi2obi.obi.wdata);
  endrule
  rule wireObiUp;
    axi2obi.obi.rsp(obiSl.gnt, obiSl.rvalid, obiSl.rdata, obiSl.err);
  endrule

  rule wireAxiDown;
    axiSl.aw_in(avmm2axi.axi.awvalid, avmm2axi.axi.awaddr, avmm2axi.axi.awprot);
    axiSl.w_in(avmm2axi.axi.wvalid, avmm2axi.axi.wdata, avmm2axi.axi.wstrb);
    axiSl.b_in(avmm2axi.axi.bready);
    axiSl.ar_in(avmm2axi.axi.arvalid, avmm2axi.axi.araddr, avmm2axi.axi.arprot);
    axiSl.r_in(avmm2axi.axi.rready);
  endrule
  rule wireAxiUp;
    avmm2axi.axi.aw_ready(axiSl.awready);
    avmm2axi.axi.w_ready(axiSl.wready);
    avmm2axi.axi.b_rsp(axiSl.bvalid, axiSl.bresp);
    avmm2axi.axi.ar_ready(axiSl.arready);
    avmm2axi.axi.r_rsp(axiSl.rvalid, axiSl.rdata, axiSl.rresp);
  endrule

  rule wireCsrDown;
    csrSl.req(apb2csr.csr.adr, apb2csr.csr.we, apb2csr.csr.re, apb2csr.csr.dat_w);
  endrule
  rule wireCsrUp;
    apb2csr.csr.rsp(csrSl.dat_r);
  endrule

  // Bus-driver state machine via RegTarget adopt interfaces
  Reg#(Bit#(2))          st[2]  <- mkCReg(2, 0); // 0=IDLE, 1=ISSUE, 2=WAIT
  Reg#(Bit#(2))          idx    <- mkConfigReg(0);
  Reg#(RegReq#(AW, DW))  reqR   <- mkConfigReg(unpack(0));
  Reg#(Bool)             got[2] <- mkCReg(2, False);
  Reg#(RegRsp#(DW))      rspR   <- mkConfigReg(unpack(0));

  Reg#(Bool)     monGo  <- mkConfigReg(False);
  Reg#(Bool)     monReq <- mkConfigReg(False);
  Reg#(Bool)     monGnt <- mkConfigReg(False);
  Reg#(Bit#(AW)) monAdr <- mkConfigReg(0);

  rule driveTargets;
    tObi.req(st[0] == 1 && idx == 0, reqR);
    tAxi.req(st[0] == 1 && idx == 1, reqR);
    tAvmm.req(st[0] == 1 && idx == 2, reqR);
    tApb.req(st[0] == 1 && idx == 3, reqR);

    Bool rdy = (idx == 0) ? tObi.ready : (idx == 1) ? tAxi.ready : (idx == 2) ? tAvmm.ready : tApb.ready;
    Bool rspV = (idx == 0) ? tObi.rspValid : (idx == 1) ? tAxi.rspValid : (idx == 2) ? tAvmm.rspValid : tApb.rspValid;
    RegRsp#(DW) rspX = (idx == 0) ? tObi.rsp : (idx == 1) ? tAxi.rsp : (idx == 2) ? tAvmm.rsp : tApb.rsp;

    if (st[0] == 1 && rdy) begin
      st[0] <= 2;
    end else if (st[0] == 2 && rspV) begin
      st[0]  <= 0;
      got[0] <= True;
      rspR   <= rspX;
    end
  endrule

  rule driveMon (monGo);
    obiMon.sample(monReq, monGnt, True, monAdr, False);
  endrule

  Reg#(Bit#(16)) wdCyc <- mkConfigReg(0);
  rule watchdog;
    wdCyc <= wdCyc + 1;
    if (wdCyc > 500) begin $display("FAIL TIMEOUT EcoBridgeTb"); $finish(1); end
  endrule

  function Stmt xfer(Bit#(2) bIdx, Bool wr, Bit#(AW) adr, Bit#(DW) wd) = seq
    action
      idx    <= bIdx;
      reqR   <= RegReq { addr: adr, write: wr, wdata: wd, wstrb: wr ? '1 : 0 };
      got[1] <= False;
      st[1]  <= 1;
    endaction
    await(got[1]);
  endseq;

  mkAutoFSM(seq
    if (!isWordAligned(8'h08) || isWordAligned(8'h06) || !isWriteStrobeNonZero(4'h5) ||
        !isValidAvmmResp(2'b00) || isValidAvmmResp(2'b01)) action
      $display("FAIL BusChecks"); $finish(1);
    endaction

    // 0: ObiToRegbus write, read, err
    xfer(0, True,  'h04, 'h11223344);
    if (rspR.err) action $display("FAIL ObiToRegbus wr err"); $finish(1); endaction
    xfer(0, False, 'h04, 0);
    if (rspR.err || rspR.rdata[31:0] != 32'h11223344) action $display("FAIL ObiToRegbus rd=%h", rspR.rdata); $finish(1); endaction
    xfer(0, False, 'h0C, 0);
    if (!rspR.err) action $display("FAIL ObiToRegbus err expected"); $finish(1); endaction

    // 1: Axi4LiteToObi
    xfer(1, True,  'h04, 'h22334455);
    xfer(1, False, 'h04, 0);
    if (rspR.err || rspR.rdata[31:0] != 32'h22334455) action $display("FAIL Axi4LiteToObi rd=%h", rspR.rdata); $finish(1); endaction

    // 2: AvmmToAxi4Lite
    xfer(2, True,  'h04, 'h33445566);
    xfer(2, False, 'h04, 0);
    if (rspR.err || rspR.rdata[31:0] != 32'h33445566) action $display("FAIL AvmmToAxi4Lite rd=%h", rspR.rdata); $finish(1); endaction

    // 3: Apb4ToLiteCsr
    xfer(3, True,  'h04, 'h44556677);
    xfer(3, False, 'h04, 0);
    if (rspR.err || rspR.rdata[31:0] != 32'h44556677) action $display("FAIL Apb4ToLiteCsr rd=%h", rspR.rdata); $finish(1); endaction

    // ObiMonitor checks: hold req while !gnt -> clean; change addr while !gnt -> fault
    action monAdr <= 'h04; monReq <= True; monGnt <= False; monGo <= True; endaction
    delay(1);
    if (obiMon.fault) action $display("FAIL ObiMonitor false positive"); $finish(1); endaction
    action monAdr <= 'h08; endaction
    delay(2);
    if (!obiMon.fault) action $display("FAIL ObiMonitor missed fault"); $finish(1); endaction
    action monGo <= False; obiMon.clear; endaction
    delay(1);
    if (obiMon.fault) action $display("FAIL ObiMonitor clear"); $finish(1); endaction

    $display("PASS EcoBridgeTb");
  endseq);
endmodule

endpackage
