package Uart16550;

import Vector::*;
import ConfigReg::*;
import RegIf::*;
import Uart16550Regs::*;

typedef struct {
  String mode;
} Uart16550Cfg;

interface Uart16550Pins;
  (* always_ready, result = "tx" *) method Bit#(1) tx;
  (* always_ready, always_enabled, prefix = "" *)
  method Action rx((* port = "rx" *) Bit#(1) v);
  (* always_ready, result = "rs485_de" *) method Bit#(1) de;
endinterface

interface Uart16550Ifc#(numeric type aw, numeric type dw, numeric type fifoDepth);
  interface RegIf#(aw, dw) regs;
  interface Uart16550Pins pins;
  (* always_ready *) method Bool irq;
endinterface

typedef TLog#(fifoDepth) PtrW#(numeric type fifoDepth);
typedef TAdd#(TLog#(fifoDepth), 1) CntW#(numeric type fifoDepth);

module mkUart16550#(Uart16550Cfg cfg)(Uart16550Ifc#(aw, dw, fifoDepth))
    provisos (Mul#(TDiv#(dw, 8), 8, dw), Add#(_a, 8, aw),
              Add#(_w0, 8, dw), Add#(_w1, 32, dw));

  Uart16550RegsIfc#(aw, dw) r <- mkUart16550Regs;

  Integer depth = valueOf(fifoDepth);
  Bool isRs485 = (cfg.mode == "rs485");

  Vector#(fifoDepth, Reg#(Bit#(8))) rxMem <- replicateM(mkConfigReg(0));
  Reg#(Bit#(PtrW#(fifoDepth))) rxHd <- mkConfigReg(0);
  Reg#(Bit#(PtrW#(fifoDepth))) rxTl <- mkConfigReg(0);
  Reg#(Bit#(CntW#(fifoDepth))) rxCnt <- mkConfigReg(0);

  Vector#(fifoDepth, Reg#(Bit#(8))) txMem <- replicateM(mkConfigReg(0));
  Reg#(Bit#(PtrW#(fifoDepth))) txHd <- mkConfigReg(0);
  Reg#(Bit#(PtrW#(fifoDepth))) txTl <- mkConfigReg(0);
  Reg#(Bit#(CntW#(fifoDepth))) txCnt <- mkConfigReg(0);

  Reg#(Bit#(8)) dllR <- mkConfigReg(1);
  Reg#(Bit#(8)) dlmR <- mkConfigReg(0);

  Wire#(Bit#(1)) rxIn <- mkDWire(1);
  Reg#(Bit#(1))  rxPrev <- mkConfigReg(1);
  Reg#(Bit#(4))  rxSt   <- mkConfigReg(0);
  Reg#(Bit#(16)) rxDiv  <- mkConfigReg(0);
  Reg#(Bit#(8))  rxSh   <- mkConfigReg(0);

  Reg#(Bit#(4))  txSt   <- mkConfigReg(0);
  Reg#(Bit#(16)) txDiv  <- mkConfigReg(0);
  Reg#(Bit#(10)) txSh   <- mkConfigReg(10'h3FF);

  Reg#(Bool)     popRxP[2]   <- mkCReg(2, False);
  Reg#(Bool)     pushTxP[2]  <- mkCReg(2, False);
  Reg#(Bit#(8))  pushValR[2] <- mkCReg(2, 0);
  Reg#(Bool)     clrRxP[2]   <- mkCReg(2, False);
  Reg#(Bool)     clrTxP[2]   <- mkCReg(2, False);

  Bit#(16) divLoad = ({ dlmR, dllR } == 0) ? 16'd1 : { dlmR, dllR };
  Bool dlab = (r.lcr[7] == 1'b1);
  Bool loop = (r.mcr[4] == 1'b1);
  Bool rxReady = (rxCnt != 0);
  Bool txEmpty = (txCnt == 0);
  Bool txIdle  = (txCnt == 0) && (txSt == 0);

  Bool rdaIrq  = rxReady && (r.ier[0] == 1'b1);
  Bool threIrq = txEmpty && (r.ier[1] == 1'b1);
  Bit#(8) iirVal = rdaIrq ? 8'hC4 : (threIrq ? 8'hC2 : 8'hC1);
  Bit#(8) lsrVal = { 1'b0, pack(txIdle), pack(txEmpty), 4'b0, pack(rxReady) };
  Bit#(8) msrVal = loop ? { r.mcr[3:2], r.mcr[0], r.mcr[1], 4'b0 } : 8'hB0;
  Bit#(8) rxHeadVal = rxReady ? rxMem[rxHd] : 8'h00;

  (* no_implicit_conditions, fire_when_enabled *)
  rule drive_regs;
    Bit#(16) fd16 = fromInteger(depth);
    Bit#(32) scrTouch = zeroExtend(r.scr);
    r.arch_id_in(32'h0600_0054 | (scrTouch & 0));
    r.cap_in({ 15'b0, pack(isRs485), fd16 });
    r.version_in(32'h0001_0000);
    r.iir_in({ 24'b0, iirVal });
    r.lsr_in({ 24'b0, lsrVal });
    r.msr_in({ 24'b0, msrVal });
    r.rbr_in({ 24'b0, rxHeadVal });
  endrule

  rule step_rx_tx;
    Bool doPushRx = False;
    Bit#(8) rxByte = 0;

    Bool swPushTx = pushTxP[0];
    Bit#(8) swTxD = pushValR[0];
    Bool clrRx = clrRxP[0];
    Bool clrTx = clrTxP[0];
    Bool popRx = popRxP[0];
    pushTxP[0] <= False;
    clrRxP[0]  <= False;
    clrTxP[0]  <= False;
    popRxP[0]  <= False;

    // TX shift engine or loopback
    Bool txDeq = False;
    if (clrTx) begin
      txHd <= 0; txTl <= 0; txCnt <= 0; txSt <= 0;
    end else if (loop && swPushTx) begin
      doPushRx = True;
      rxByte   = swTxD;
    end else begin
      Bit#(PtrW#(fifoDepth)) nxTxTl = txTl;
      Bit#(CntW#(fifoDepth)) nxTxCnt = txCnt;
      if (swPushTx && txCnt < fromInteger(depth)) begin
        txMem[txTl] <= swTxD;
        nxTxTl  = txTl + 1;
        nxTxCnt = nxTxCnt + 1;
      end
      if (txSt == 0) begin
        if (nxTxCnt != 0) begin
          txSh  <= { 1'b1, txMem[txHd], 1'b0 };
          txSt  <= 10;
          txDiv <= divLoad - 1;
          txHd  <= txHd + 1;
          txDeq = True;
        end
      end else begin
        if (txDiv == 0) begin
          txSh <= { 1'b1, txSh[9:1] };
          txSt <= txSt - 1;
          txDiv <= divLoad - 1;
        end else begin
          txDiv <= txDiv - 1;
        end
      end
      if (txDeq) nxTxCnt = nxTxCnt - 1;
      txTl  <= nxTxTl;
      txCnt <= nxTxCnt;
    end

    // External serial RX receiver (when not in loopback)
    rxPrev <= rxIn;
    if (!loop && !doPushRx) begin
      if (rxSt == 0) begin
        if (rxPrev == 1'b1 && rxIn == 1'b0) begin
          rxSt  <= 1;
          rxDiv <= divLoad >> 1;
        end
      end else begin
        if (rxDiv == 0) begin
          if (rxSt < 9) begin
            rxSh  <= { rxIn, rxSh[7:1] };
            rxSt  <= rxSt + 1;
            rxDiv <= divLoad - 1;
          end else begin
            doPushRx = True;
            rxByte   = rxSh;
            rxSt     <= 0;
          end
        end else begin
          rxDiv <= rxDiv - 1;
        end
      end
    end

    // Single update to RX FIFO
    if (clrRx) begin
      rxHd <= 0; rxTl <= 0; rxCnt <= 0;
    end else begin
      Bit#(PtrW#(fifoDepth)) nxHd = rxHd;
      Bit#(PtrW#(fifoDepth)) nxTl = rxTl;
      Bit#(CntW#(fifoDepth)) nxCnt = rxCnt;
      if (popRx && nxCnt != 0) begin
        nxHd  = rxHd + 1;
        nxCnt = nxCnt - 1;
      end
      if (doPushRx && nxCnt < fromInteger(depth)) begin
        rxMem[rxTl] <= rxByte;
        nxTl  = rxTl + 1;
        nxCnt = nxCnt + 1;
      end
      rxHd  <= nxHd;
      rxTl  <= nxTl;
      rxCnt <= nxCnt;
    end
  endrule

  interface RegIf regs;
    method ActionValue#(RegRsp#(dw)) access(RegReq#(aw, dw) req);
      Bit#(8) a = truncate(req.addr);
      if (a == 8'h00) begin
        if (dlab) begin
          if (req.write) begin dllR <= truncate(req.wdata); return RegRsp { rdata: 0, err: False }; end
          else return RegRsp { rdata: zeroExtend(dllR), err: False };
        end else if (!req.write) begin
          popRxP[1] <= True;
          return RegRsp { rdata: zeroExtend(rxHeadVal), err: False };
        end else begin
          pushTxP[1]  <= True;
          pushValR[1] <= truncate(req.wdata);
          if (loop) begin
            return RegRsp { rdata: 0, err: False };
          end else begin
            let rsp <- r.regs.access(req);
            return rsp;
          end
        end
      end else if (a == 8'h04 && dlab) begin
        if (req.write) begin dlmR <= truncate(req.wdata); return RegRsp { rdata: 0, err: False }; end
        else return RegRsp { rdata: zeroExtend(dlmR), err: False };
      end else begin
        if (req.write && a == 8'h24) begin
          if (req.wdata[1] == 1'b1) clrRxP[1] <= True;
          if (req.wdata[2] == 1'b1) clrTxP[1] <= True;
        end
        let rsp <- r.regs.access(req);
        return rsp;
      end
    endmethod
  endinterface

  interface Uart16550Pins pins;
    method Bit#(1) tx = loop ? 1'b1 : txSh[0];
    method Action rx(Bit#(1) v); rxIn <= v; endmethod
    method Bit#(1) de = (isRs485 && txSt != 0) ? 1'b1 : 1'b0;
  endinterface

  method Bool irq = rdaIrq || threIrq;
endmodule

endpackage
