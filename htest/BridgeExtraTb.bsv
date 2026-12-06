package BridgeExtraTb;

import BridgeCfg::*;
import StmtFSM::*;
import ConfigReg::*;
import RegIf::*;
import Apb4::*;
import Axi4Lite::*;
import Wishbone::*;
import Bridge::*;

module mkExtraDev(RegIf#(AW, DW));
  Reg#(Bit#(DW)) v <- mkReg(0);
  method ActionValue#(RegRsp#(DW)) access(RegReq#(AW, DW) r);
    Bool er = r.addr == 'h0C;
    if (r.write && !er && r.addr == 'h04)
      v <= applyStrb(v, r.wdata, r.wstrb);
    return RegRsp { rdata: v, err: er };
  endmethod
endmodule

(* synthesize *)
module mkBridgeExtraTb(Empty);
  RegIf#(AW, DW)         dev <- mkExtraDev;
  WbSlavePins#(AW, DW)   wbDev <- mkWbBind(dev);
  Axi4LiteToWb#(AW, DW)  axi2wb <- mkAxi4LiteToWb;
  Apb4ToAxi4Lite#(AW, DW) apb2axi <- mkApb4ToAxi4Lite;

  Apb4MonitorIfc#(AW)     apbMon <- mkApb4Monitor;
  Axi4LiteMonitorIfc#(AW) axiMon <- mkAxi4LiteMonitor;

  Reg#(Bool)     psel[2]    <- mkCReg(2, False);
  Reg#(Bool)     penable[2] <- mkCReg(2, False);
  Reg#(Bool)     pwrite     <- mkConfigReg(False);
  Reg#(Bit#(AW)) paddr      <- mkConfigReg(0);
  Reg#(Bit#(DW)) pwdata     <- mkConfigReg(0);
  Reg#(Bool)     done[2]    <- mkCReg(2, False);
  Reg#(Bit#(DW)) rdata      <- mkConfigReg(0);
  Reg#(Bool)     slverr     <- mkConfigReg(False);
  Reg#(Bool)     bad        <- mkConfigReg(False);

  Reg#(Bool)     monApbSel <- mkReg(False);
  Reg#(Bool)     monApbEn  <- mkReg(False);
  Reg#(Bool)     monAxiAwV <- mkReg(False);

  rule axi_down;
    axi2wb.axi.aw_in(apb2axi.axi.awvalid, apb2axi.axi.awaddr, apb2axi.axi.awprot);
    axi2wb.axi.w_in(apb2axi.axi.wvalid, apb2axi.axi.wdata, apb2axi.axi.wstrb);
    axi2wb.axi.b_in(apb2axi.axi.bready);
    axi2wb.axi.ar_in(apb2axi.axi.arvalid, apb2axi.axi.araddr, apb2axi.axi.arprot);
    axi2wb.axi.r_in(apb2axi.axi.rready);
  endrule

  rule axi_up;
    apb2axi.axi.aw_ready(axi2wb.axi.awready);
    apb2axi.axi.w_ready(axi2wb.axi.wready);
    apb2axi.axi.b_rsp(axi2wb.axi.bvalid, axi2wb.axi.bresp);
    apb2axi.axi.ar_ready(axi2wb.axi.arready);
    apb2axi.axi.r_rsp(axi2wb.axi.rvalid, axi2wb.axi.rdata, axi2wb.axi.rresp);
  endrule

  rule wb_down;
    wbDev.req(axi2wb.wb.cyc, axi2wb.wb.stb, axi2wb.wb.we,
              axi2wb.wb.adr, axi2wb.wb.dat, axi2wb.wb.sel);
  endrule

  rule wb_up;
    axi2wb.wb.rsp(wbDev.ack, wbDev.err, wbDev.stall, wbDev.rdata);
  endrule

  rule drive_apb;
    apb2axi.apb.req(paddr, 3'b000, psel[0], penable[0], pwrite, pwdata, '1);
    if (psel[0] && penable[0] && apb2axi.apb.pready) begin
      psel[0] <= False;
      penable[0] <= False;
      rdata <= apb2axi.apb.prdata;
      slverr <= apb2axi.apb.pslverr;
      done[0] <= True;
    end
  endrule

  rule drive_mons;
    apbMon.sample(monApbSel, monApbEn, False, 'h04, False);
    axiMon.sample(monAxiAwV, False, 'h04, False, True, False, True, 0);
  endrule

  function Stmt apbXfer(Bool w, Bit#(AW) a, Bit#(DW) d) = seq
    action pwrite <= w; paddr <= a; pwdata <= d; psel[1] <= True; penable[1] <= False; done[1] <= False; endaction
    action penable[1] <= True; endaction
    await(done[1]);
  endseq;

  Stmt test = seq
    apbXfer(True,  'h04, 'hA5A55A5A);
    if (slverr) action $display("FAIL BridgeExtraTb write err"); bad <= True; endaction
    apbXfer(False, 'h04, 0);
    if (slverr || rdata != 'hA5A55A5A) action $display("FAIL BridgeExtraTb read %08h", rdata); bad <= True; endaction
    apbXfer(False, 'h0C, 0);
    if (!slverr) action $display("FAIL BridgeExtraTb err addr"); bad <= True; endaction

    // Monitor checks: drop penable/awvalid while ready==0 -> fault must latch
    action monApbSel <= True; monApbEn <= True; monAxiAwV <= True; endaction
    delay(1);
    action if (apbMon.fault || axiMon.fault) begin $display("FAIL monitor false positive"); bad <= True; end endaction
    action monApbEn <= False; monAxiAwV <= False; endaction
    delay(2);
    action
      if (!apbMon.fault || !axiMon.fault) begin
        $display("FAIL monitor missed violation apb=%0d axi=%0d", apbMon.fault, axiMon.fault);
        bad <= True;
      end
      apbMon.clear;
      axiMon.clear;
    endaction
    delay(1);
    action
      if (apbMon.fault || axiMon.fault) begin $display("FAIL monitor clear"); bad <= True; end
      if (bad) $display("FAILED");
      else $display("PASS bridge_extra: APB4->AXI4Lite->Wishbone and protocol monitors passed");
      $finish(bad ? 1 : 0);
    endaction
  endseq;

  FSM fsm <- mkFSM(test);
  Reg#(Bool) go <- mkReg(False);
  Reg#(UInt#(12)) cyc <- mkReg(0);
  rule start (!go); go <= True; fsm.start; endrule
  rule wdt;
    cyc <= cyc + 1;
    if (cyc > 2000) begin $display("TIMEOUT"); $finish(1); end
  endrule
endmodule

endpackage
