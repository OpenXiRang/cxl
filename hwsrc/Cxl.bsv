package Cxl;

import Vector::*;
import ConfigReg::*;
import RegIf::*;
import CxlRegs::*;

typedef struct {
  Bool events;
} CxlCfg;

interface CxlIfc#(numeric type aw, numeric type dw, numeric type lsaWords);
  interface RegIf#(aw, dw) regs;
  (* always_ready *) method Bool irq;
endinterface

module mkCxl#(CxlCfg cfg)(CxlIfc#(aw, dw, lsaWords))
    provisos (Mul#(TDiv#(dw, 8), 8, dw), Add#(_a, 8, aw),
              Add#(_w0, 1, dw), Add#(_w1, 16, dw), Add#(_w2, 32, dw),
              Add#(_idx, TLog#(lsaWords), 32));

  CxlRegsIfc#(aw, dw) r <- mkCxlRegs(CxlRegsCfg { events: cfg.events });

  Integer nLsa = valueOf(lsaWords);
  Vector#(lsaWords, Reg#(Bit#(32))) lsa <- replicateM(mkConfigReg(0));

  Reg#(Bit#(32)) mbStsR  <- mkConfigReg(0);
  Reg#(Bit#(32)) mbRsp0R <- mkConfigReg(0);
  Reg#(Bit#(32)) mbRsp1R <- mkConfigReg(0);
  Reg#(Bit#(32)) evtR[2] <- mkCReg(2, 0);

  Reg#(Bool)     mbPend[2] <- mkCReg(2, False);

  Bit#(TLog#(lsaWords)) directIdx = truncate(r.lsa_idx);
  Bit#(32) directVal = (r.lsa_idx < fromInteger(nLsa)) ? lsa[directIdx] : 0;
  Bool hdmCommitted = (r.hdm_ctrl_en == 1'b1) && (r.hdm0_ctrl_commit == 1'b1) && (r.hdm0_size_lo != 0);

  (* no_implicit_conditions, fire_when_enabled *)
  rule drive_regs;
    Bit#(16) nw = fromInteger(nLsa);
    r.arch_id_in(32'h0600_004F);
    r.cap_in({ 15'b0, pack(cfg.events), nw });
    r.version_in(32'h0001_0000);
    r.hdm_cap_in(32'h0000_0011); // 1 decoder, 32/64b
    r.hdm0_sts_in({ 21'b0, pack(hdmCommitted), r.hdm0_ctrl_commit, 9'b0 });
    r.mb_cap_in(32'h0000_0008); // 256B mailbox
    r.mb_sts_in(mbStsR);
    r.mb_rsp0_in(mbRsp0R);
    r.mb_rsp1_in(mbRsp1R);
    r.lsa_rdata_in(directVal);
    r.event_sts_in(cfg.events ? evtR[0] : 0);
  endrule

  rule step_core (mbPend[0]);
    mbPend[0] <= False;
    Bit#(16) op = r.mb_cmd_op;
    Bit#(16) plen = r.mb_cmd_len;
    Bit#(TLog#(lsaWords)) idx = truncate(r.mb_pl0);
    Bool okLsa = (r.mb_pl0 < fromInteger(nLsa)) && (plen <= 16'd256);
    case (op)
      16'h4000: begin
        mbRsp0R <= 32'h4358_4C33; // "CXL3"
        mbRsp1R <= fromInteger(nLsa) << 2;
        mbStsR  <= 32'h0000_0000;
      end
      16'h4200: begin
        mbRsp0R <= 32'h001E_0001; // Normal temp / healthy
        mbRsp1R <= r.hdm0_base_lo;
        mbStsR  <= 32'h0000_0000;
      end
      16'h4102: begin
        if (okLsa) begin mbRsp0R <= lsa[idx]; mbStsR <= 0; end
        else mbStsR <= 32'h0000_0002; // INVALID_INPUT
      end
      16'h4103: begin
        if (okLsa) begin lsa[idx] <= r.mb_pl1; mbStsR <= 0; end
        else mbStsR <= 32'h0000_0002;
      end
      16'h0100: begin
        if (cfg.events) begin mbRsp0R <= evtR[0]; mbStsR <= 0; end
        else mbStsR <= 32'h0000_0003;
      end
      16'h0101: begin
        if (cfg.events) begin evtR[0] <= evtR[0] & ~r.mb_pl0; mbStsR <= 0; end
        else mbStsR <= 32'h0000_0003;
      end
      default: mbStsR <= 32'h0000_0003; // UNSUPPORTED
    endcase
  endrule

  rule catch_sw;
    if (cfg.events) begin
      Bit#(32) nxEvt = evtR[1];
      if (r.event_inj_wr) nxEvt = nxEvt | r.event_inj_wr_val;
      if (r.event_clr_wr) nxEvt = nxEvt & ~r.event_clr_wr_val;
      evtR[1] <= nxEvt;
    end
    if (r.mb_ctrl_wr && r.mb_ctrl_wr_val[0] == 1'b1) mbPend[1] <= True;
  endrule

  interface regs = r.regs;
  method Bool irq = cfg.events && ((evtR[0] & r.event_en) != 0);
endmodule

endpackage
