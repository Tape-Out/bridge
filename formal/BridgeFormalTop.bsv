package BridgeFormalTop;

import BusChecks::*;
import Bridge::*;

interface BridgeFormalIfc;
  (* always_ready, always_enabled *)
  method Action apbSample(Bool psel, Bool penable, Bool pwrite, Bit#(8) paddr, Bool pready);
  (* always_ready *) method Bool apbFault;
  (* always_ready *) method Bool validAvmmResp(Bit#(2) r);
endinterface

(* synthesize *)
module mkBridgeFormalTop(BridgeFormalIfc);
  Apb4MonitorIfc#(8) mon <- mkApb4Monitor;

  method Action apbSample(Bool psel, Bool penable, Bool pwrite, Bit#(8) paddr, Bool pready) =
    mon.sample(psel, penable, pwrite, paddr, pready);
  method Bool apbFault = mon.fault;
  method Bool validAvmmResp(Bit#(2) r) = isValidAvmmResp(r);
endmodule

endpackage
