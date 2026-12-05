package Probe;

import BridgeCfg::*;
import Apb4::*;
import Axi4Lite::*;
import Bridge::*;

(* synthesize *)
module mkApb4ToAxi4LiteProbe(Apb4ToAxi4Lite#(AW, DW));
  let b <- mkApb4ToAxi4Lite;
  return b;
endmodule

endpackage
