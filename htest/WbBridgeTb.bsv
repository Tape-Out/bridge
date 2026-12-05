package WbBridgeTb;

import BridgeCfg::*;
import StmtFSM::*;
import ConfigReg::*;
import RegIf::*;
import Apb4::*;
import Axi4Lite::*;
import Wishbone::*;
import Bridge::*;

module mkWbTargetDev(RegIf#(AW, DW));
  Reg#(Bit#(DW)) v <- mkReg(0);
  method ActionValue#(RegRsp#(DW)) access(RegReq#(AW, DW) r);
    Bool er = r.addr == 'h0C;
    if (r.write && !er && r.addr == 'h04)
      v <= applyStrb(v, r.wdata, r.wstrb);
    return RegRsp { rdata: v, err: er };
  endmethod
endmodule

(* synthesize *)
module mkWbBridgeTb(Empty);
  RegIf#(AW, DW)             dev <- mkWbTargetDev;
  Axi4LiteSlavePins#(AW, DW) axiDev <- mkAxi4LiteBind(dev);
  WbToAxi4Lite#(AW, DW)      wb2axi <- mkWbToAxi4Lite;
  Apb4ToWb#(AW, DW)          apb2wb <- mkApb4ToWb;

  Reg#(Bool)     psel[2]    <- mkCReg(2, False);
  Reg#(Bool)     penable[2] <- mkCReg(2, False);
  Reg#(Bool)     pwrite     <- mkConfigReg(False);
  Reg#(Bit#(AW)) paddr      <- mkConfigReg(0);
  Reg#(Bit#(DW)) pwdata     <- mkConfigReg(0);
  Reg#(Bit#(TDiv#(DW, 8))) pstrb <- mkConfigReg(0);
  Reg#(Bool)     done[2]    <- mkCReg(2, False);
  Reg#(Bit#(DW)) rdata      <- mkConfigReg(0);
  Reg#(Bool)     slverr     <- mkConfigReg(False);
  Reg#(Bool)     bad        <- mkConfigReg(False);

  rule wb_down;
    wb2axi.wb.req(apb2wb.wb.cyc, apb2wb.wb.stb, apb2wb.wb.we,
                  apb2wb.wb.adr, apb2wb.wb.dat, apb2wb.wb.sel);
  endrule

  rule wb_up;
    apb2wb.wb.rsp(wb2axi.wb.ack, wb2axi.wb.err, wb2axi.wb.stall, wb2axi.wb.rdata);
  endrule

  rule axi_down;
    axiDev.aw_in(wb2axi.axi.awvalid, wb2axi.axi.awaddr, wb2axi.axi.awprot);
    axiDev.w_in(wb2axi.axi.wvalid, wb2axi.axi.wdata, wb2axi.axi.wstrb);
    axiDev.b_in(wb2axi.axi.bready);
    axiDev.ar_in(wb2axi.axi.arvalid, wb2axi.axi.araddr, wb2axi.axi.arprot);
    axiDev.r_in(wb2axi.axi.rready);
  endrule

  rule axi_up;
    wb2axi.axi.aw_ready(axiDev.awready);
    wb2axi.axi.w_ready(axiDev.wready);
    wb2axi.axi.b_rsp(axiDev.bvalid, axiDev.bresp);
    wb2axi.axi.ar_ready(axiDev.arready);
    wb2axi.axi.r_rsp(axiDev.rvalid, axiDev.rdata, axiDev.rresp);
  endrule

  rule drive_apb;
    apb2wb.apb.req(paddr, 3'b000, psel[0], penable[0], pwrite, pwdata, pstrb);
    if (psel[0] && penable[0] && apb2wb.apb.pready) begin
      psel[0] <= False;
      penable[0] <= False;
      rdata <= apb2wb.apb.prdata;
      slverr <= apb2wb.apb.pslverr;
      done[0] <= True;
    end
  endrule

  function Stmt apbXfer(Bool w, Bit#(AW) a, Bit#(DW) d, Bit#(TDiv#(DW, 8)) s) = seq
    action pwrite <= w; paddr <= a; pwdata <= d; pstrb <= s; psel[1] <= True; penable[1] <= False; done[1] <= False; endaction
    action penable[1] <= True; endaction
    await(done[1]);
  endseq;

  Stmt test = seq
    apbXfer(True,  'h04, 'h13572468, '1);
    if (slverr) action $display("FAIL WbBridgeTb write error"); bad <= True; endaction
    apbXfer(False, 'h04, 0, '1);
    if (slverr || rdata != 'h13572468) action
      $display("FAIL WbBridgeTb read %08h err=%0d", rdata, slverr);
      bad <= True;
    endaction
    apbXfer(False, 'h0C, 0, '1);
    if (!slverr) action $display("FAIL WbBridgeTb error addr did not report err"); bad <= True; endaction
    action
      if (bad) $display("FAILED");
      else $display("PASS wb-bridge: APB4 -> Wishbone -> AXI4-Lite round-trip passed");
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
