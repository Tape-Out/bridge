package Bridge;

// 总线之间的桥：上游总线的完成方 + 下游总线的发起方，中间是中立的会停顿目标。桥本身是 hwcore
// 里 Bus 类型类的一个泛型函数，这里只给常用的几对配上出芯片的引脚，做成可以综合的顶层。

import RegIf::*;
import Bus::*;
import Apb4::*;
import Axi4Lite::*;
import Tilelink::*;
import Wishbone::*;
import Obi::*;
import Regbus::*;
import LiteCsr::*;
import Avalon::*;
import BusChecks::*;

interface Apb4ToAxi4Lite#(numeric type aw, numeric type dw);
  interface Apb4SlavePins#(aw, dw)      apb;
  interface Axi4LiteMasterPins#(aw, dw) axi;
endinterface

// 类型类的方法定死在 Module 上，调它的模块也要写明 [Module]，否则 bsc 推成 IsModule 多态报 T0029
module [Module] mkApb4ToAxi4Lite(Apb4ToAxi4Lite#(aw, dw));
  Axi4LiteWire#(aw, dw)  w  <- mkAxi4LiteWire;
  Apb4SlavePins#(aw, dw) up <- bridge(w.slave);
  interface apb = up;
  interface axi = w.master;
endmodule

interface Apb4ToTlul#(numeric type aw, numeric type dw, numeric type sw);
  interface Apb4SlavePins#(aw, dw)      apb;
  interface TlulMasterPins#(aw, dw, sw) tl;
endinterface

module [Module] mkApb4ToTlul(Apb4ToTlul#(aw, dw, sw))
    provisos (Mul#(TDiv#(dw, 8), 8, dw));
  TlulWire#(aw, dw, sw)  w  <- mkTlulWire;
  Apb4SlavePins#(aw, dw) up <- bridge(w.slave);
  interface apb = up;
  interface tl  = w.master;
endmodule

interface Apb4ToWb#(numeric type aw, numeric type dw);
  interface Apb4SlavePins#(aw, dw) apb;
  interface WbMasterPins#(aw, dw)  wb;
endinterface

module [Module] mkApb4ToWb(Apb4ToWb#(aw, dw));
  WbWire#(aw, dw)        w  <- mkWbWire;
  Apb4SlavePins#(aw, dw) up <- bridge(w.slave);
  interface apb = up;
  interface wb  = w.master;
endmodule

interface WbToAxi4Lite#(numeric type aw, numeric type dw);
  interface WbSlavePins#(aw, dw)        wb;
  interface Axi4LiteMasterPins#(aw, dw) axi;
endinterface

module [Module] mkWbToAxi4Lite(WbToAxi4Lite#(aw, dw));
  Axi4LiteWire#(aw, dw) w  <- mkAxi4LiteWire;
  WbSlavePins#(aw, dw)  up <- bridge(w.slave);
  interface wb  = up;
  interface axi = w.master;
endmodule

interface Axi4LiteToTlul#(numeric type aw, numeric type dw, numeric type sw);
  interface Axi4LiteSlavePins#(aw, dw)  axi;
  interface TlulMasterPins#(aw, dw, sw) tl;
endinterface

module [Module] mkAxi4LiteToTlul(Axi4LiteToTlul#(aw, dw, sw))
    provisos (Mul#(TDiv#(dw, 8), 8, dw));
  TlulWire#(aw, dw, sw)        w  <- mkTlulWire;
  Axi4LiteSlavePins#(aw, dw)   up <- bridge(w.slave);
  interface axi = up;
  interface tl  = w.master;
endmodule

interface Axi4LiteToWb#(numeric type aw, numeric type dw);
  interface Axi4LiteSlavePins#(aw, dw) axi;
  interface WbMasterPins#(aw, dw)      wb;
endinterface

module [Module] mkAxi4LiteToWb(Axi4LiteToWb#(aw, dw));
  WbWire#(aw, dw)              w  <- mkWbWire;
  Axi4LiteSlavePins#(aw, dw)   up <- bridge(w.slave);
  interface axi = up;
  interface wb  = w.master;
endmodule

interface TlulToWb#(numeric type aw, numeric type dw, numeric type sw);
  interface TlulSlavePins#(aw, dw, sw) tl;
  interface WbMasterPins#(aw, dw)      wb;
endinterface

module [Module] mkTlulToWb(TlulToWb#(aw, dw, sw))
    provisos (Mul#(TDiv#(dw, 8), 8, dw));
  WbWire#(aw, dw)             w  <- mkWbWire;
  TlulSlavePins#(aw, dw, sw)  up <- bridge(w.slave);
  interface tl = up;
  interface wb = w.master;
endmodule

interface Apb4MonitorIfc#(numeric type aw);
  (* always_ready, always_enabled *)
  method Action sample(Bool psel, Bool penable, Bool pwrite, Bit#(aw) paddr, Bool pready);
  (* always_ready *) method Bool fault;
  method Action clear;
endinterface

module mkApb4Monitor(Apb4MonitorIfc#(aw));
  Reg#(Bool)     pend  <- mkReg(False);
  Reg#(Bool)     prevW <- mkReg(False);
  Reg#(Bit#(aw)) prevA <- mkReg(0);
  Reg#(Bool)     err   <- mkReg(False);
  PulseWire      clrPw <- mkPulseWire;

  method Action sample(Bool psel, Bool penable, Bool pwrite, Bit#(aw) paddr, Bool pready);
    if (clrPw) begin
      err <= False;
      pend <= False;
    end else begin
      if (pend && (!psel || !penable || pwrite != prevW || paddr != prevA))
        err <= True;
      pend <= psel && penable && !pready;
      prevW <= pwrite;
      prevA <= paddr;
    end
  endmethod
  method Bool fault = err;
  method Action clear; clrPw.send; endmethod
endmodule

interface Axi4LiteMonitorIfc#(numeric type aw);
  (* always_ready, always_enabled *)
  method Action sample(Bool awv, Bool awr, Bit#(aw) awa, Bool wv, Bool wr, Bool arv, Bool arr, Bit#(aw) ara);
  (* always_ready *) method Bool fault;
  method Action clear;
endinterface

module mkAxi4LiteMonitor(Axi4LiteMonitorIfc#(aw));
  Reg#(Bool)     awPend <- mkReg(False);
  Reg#(Bit#(aw)) awAddr <- mkReg(0);
  Reg#(Bool)     wPend  <- mkReg(False);
  Reg#(Bool)     arPend <- mkReg(False);
  Reg#(Bit#(aw)) arAddr <- mkReg(0);
  Reg#(Bool)     err    <- mkReg(False);
  PulseWire      clrPw  <- mkPulseWire;

  method Action sample(Bool awv, Bool awr, Bit#(aw) awa, Bool wv, Bool wr, Bool arv, Bool arr, Bit#(aw) ara);
    if (clrPw) begin
      err <= False;
      awPend <= False;
      wPend <= False;
      arPend <= False;
    end else begin
      if ((awPend && (!awv || awa != awAddr)) ||
          (wPend && !wv) ||
          (arPend && (!arv || ara != arAddr)))
        err <= True;
      awPend <= awv && !awr;
      awAddr <= awa;
      wPend  <= wv && !wr;
      arPend <= arv && !arr;
      arAddr <= ara;
    end
  endmethod
  method Bool fault = err;
  method Action clear; clrPw.send; endmethod
endmodule


interface ObiToRegbus#(numeric type aw, numeric type dw);
  interface ObiSlavePins#(aw, dw)     obi;
  interface RegbusMasterPins#(aw, dw) regbus;
endinterface

module mkObiToRegbus(ObiToRegbus#(aw, dw));
  RegbusWire#(aw, dw) w <- mkRegbusWire;
  ObiSlavePins#(aw, dw) u <- liftModule(bridge(w.slave));
  interface obi    = u;
  interface regbus = w.master;
endmodule

interface Axi4LiteToObi#(numeric type aw, numeric type dw);
  interface Axi4LiteSlavePins#(aw, dw) axi;
  interface ObiMasterPins#(aw, dw)     obi;
endinterface

module mkAxi4LiteToObi(Axi4LiteToObi#(aw, dw));
  ObiWire#(aw, dw) w <- mkObiWire;
  Axi4LiteSlavePins#(aw, dw) u <- liftModule(bridge(w.slave));
  interface axi = u;
  interface obi = w.master;
endmodule

interface ObiToAxi4Lite#(numeric type aw, numeric type dw);
  interface ObiSlavePins#(aw, dw)       obi;
  interface Axi4LiteMasterPins#(aw, dw) axi;
endinterface

module mkObiToAxi4Lite(ObiToAxi4Lite#(aw, dw));
  Axi4LiteWire#(aw, dw) w <- mkAxi4LiteWire;
  ObiSlavePins#(aw, dw) u <- liftModule(bridge(w.slave));
  interface obi = u;
  interface axi = w.master;
endmodule

interface Apb4ToLiteCsr#(numeric type aw, numeric type dw);
  interface Apb4SlavePins#(aw, dw)    apb;
  interface LiteCsrMasterPins#(aw, dw) csr;
endinterface

module mkApb4ToLiteCsr(Apb4ToLiteCsr#(aw, dw));
  LiteCsrWire#(aw, dw) w <- mkLiteCsrWire;
  Apb4SlavePins#(aw, dw) u <- liftModule(bridge(w.slave));
  interface apb = u;
  interface csr = w.master;
endmodule

interface WbToLiteCsr#(numeric type aw, numeric type dw);
  interface WbSlavePins#(aw, dw)       wb;
  interface LiteCsrMasterPins#(aw, dw) csr;
endinterface

module mkWbToLiteCsr(WbToLiteCsr#(aw, dw));
  LiteCsrWire#(aw, dw) w <- mkLiteCsrWire;
  WbSlavePins#(aw, dw) u <- liftModule(bridge(w.slave));
  interface wb  = u;
  interface csr = w.master;
endmodule

interface AvmmToAxi4Lite#(numeric type aw, numeric type dw);
  interface AvmmSlavePins#(aw, dw)      avmm;
  interface Axi4LiteMasterPins#(aw, dw) axi;
endinterface

module mkAvmmToAxi4Lite(AvmmToAxi4Lite#(aw, dw));
  Axi4LiteWire#(aw, dw) w <- mkAxi4LiteWire;
  AvmmSlavePins#(aw, dw) u <- liftModule(bridge(w.slave));
  interface avmm = u;
  interface axi  = w.master;
endmodule

interface Axi4LiteToAvmm#(numeric type aw, numeric type dw);
  interface Axi4LiteSlavePins#(aw, dw) axi;
  interface AvmmMasterPins#(aw, dw)    avmm;
endinterface

module mkAxi4LiteToAvmm(Axi4LiteToAvmm#(aw, dw));
  AvmmWire#(aw, dw) w <- mkAvmmWire;
  Axi4LiteSlavePins#(aw, dw) u <- liftModule(bridge(w.slave));
  interface axi  = u;
  interface avmm = w.master;
endmodule

interface ObiMonitorIfc#(numeric type aw);
  method Action sample(Bool req, Bool gnt, Bool we, Bit#(aw) addr, Bool rvalid);
  method Bool   fault;
  method Action clear;
endinterface

module mkObiMonitor(ObiMonitorIfc#(aw));
  Reg#(Bool)     pendR[2]  <- mkCReg(2, False);
  Reg#(Bool)     weR       <- mkReg(False);
  Reg#(Bit#(aw)) addrR     <- mkReg(0);
  Reg#(Bool)     faultR[2] <- mkCReg(2, False);

  method Action sample(Bool req, Bool gnt, Bool we, Bit#(aw) addr, Bool rvalid);
    if (isObiHoldViolation(pendR[0], weR, addrR, req, we, addr))
      faultR[0] <= True;
    if (req && !gnt) begin
      pendR[0] <= True;
      weR      <= we;
      addrR    <= addr;
    end else begin
      pendR[0] <= False;
    end
  endmethod
  method Bool   fault = faultR[1];
  method Action clear; faultR[1] <= False; pendR[1] <= False; endmethod
endmodule

endpackage
