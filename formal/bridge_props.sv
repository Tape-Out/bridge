module bridge_props (
  input logic       clk,
  input logic       rst_n,
  input logic       psel,
  input logic       penable,
  input logic       pwrite,
  input logic [7:0] paddr,
  input logic       pready,
  input logic [1:0] avmm_rsp
);
  logic       apb_fault, avmm_ok;
  logic [2:0] cyc;
  logic       sh_pend, sh_pw, sh_err;
  logic [7:0] sh_pa;

  mkBridgeFormalTop dut (
    .CLK(clk),
    .RST_N(rst_n),
    .apbSample_psel(psel),
    .apbSample_penable(penable),
    .apbSample_pwrite(pwrite),
    .apbSample_paddr(paddr),
    .apbSample_pready(pready),
    .apbFault(apb_fault),
    .validAvmmResp_r(avmm_rsp),
    .validAvmmResp(avmm_ok)
  );

  initial cyc = 3'd0;
  always @(*) assume (rst_n == (cyc != 3'd0));

  always @(posedge clk) begin
    cyc <= (cyc == 3'd7) ? 3'd7 : (cyc + 3'd1);
    if (!rst_n) begin
      sh_pend <= 1'b0;
      sh_pw   <= 1'b0;
      sh_pa   <= 8'd0;
      sh_err  <= 1'b0;
    end else begin
      if (sh_pend && (!psel || !penable || pwrite != sh_pw || paddr != sh_pa)) begin
        sh_err <= 1'b1;
      end
      sh_pend <= psel && penable && !pready;
      sh_pw   <= pwrite;
      sh_pa   <= paddr;
    end
  end

  always @(posedge clk) if (rst_n) begin
    p_apb4_fault_exact: assert (apb_fault == sh_err);
    p_avmm_resp_valid:  assert (avmm_ok == (avmm_rsp != 2'b01));
  end
endmodule
