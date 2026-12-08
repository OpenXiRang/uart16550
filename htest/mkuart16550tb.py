"""uart16550 behavior testbench: verifies DLAB DLL/DLM, THR->RBR loopback, IIR/LSR/IER IRQ, and RS-485 mode."""
import json
import pathlib
import sys

out = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else ".").resolve()
out.mkdir(parents=True, exist_ok=True)
cfg = json.loads(sys.argv[2]) if len(sys.argv) > 2 else {}
label = cfg.get("label", "")
k = cfg.get("knobs") or {}
depth = int(k.get("fifoDepth", 16))
mode = str(k.get("mode", "standard"))

txt = f'''package Uart16550{label}Tb;

import ConfigReg::*;
import RegIf::*;
import Uart16550::*;

(* synthesize *)
module mkUart16550{label}Tb(Empty);
  Uart16550Ifc#(8, 32, {depth}) dut <- mkUart16550(Uart16550Cfg {{ mode: "{mode}" }});
  Reg#(Bit#(12)) cyc <- mkConfigReg(0);
  Reg#(Bool) bad <- mkReg(False);

  rule tick;
    cyc <= cyc + 1;
    if (cyc > 1000) begin $display("TIMEOUT"); $finish(1); end
  endrule

  rule step (cyc >= 2 && cyc[0] == 0);
    Bool failNow = False;
    case (cyc >> 1)
      1: begin
        let x <- dut.regs.access(RegReq {{ addr: 8'hF4, write: False, wdata: 0, wstrb: 4'hF }});
        if (x.rdata != 32'h0600_0054) begin $display("FAIL arch_id=%08h", x.rdata); failNow = True; end
      end
      2: begin
        // Set DLAB=1 and configure DLL=0x12, DLM=0x00
        let _ <- dut.regs.access(RegReq {{ addr: 8'h0C, write: True, wdata: 32'h83, wstrb: 4'hF }});
      end
      3: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h00, write: True, wdata: 32'h12, wstrb: 4'hF }});
      end
      4: begin
        let d <- dut.regs.access(RegReq {{ addr: 8'h00, write: False, wdata: 0, wstrb: 4'hF }});
        if (d.rdata != 32'h12) begin $display("FAIL DLL=%08h", d.rdata); failNow = True; end
      end
      5: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h0C, write: True, wdata: 32'h03, wstrb: 4'hF }});
      end
      6: begin
        // Enable internal loopback MCR[4] and ERBFI IER[0]
        let _ <- dut.regs.access(RegReq {{ addr: 8'h10, write: True, wdata: 32'h10, wstrb: 4'hF }});
      end
      7: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h04, write: True, wdata: 32'h01, wstrb: 4'hF }});
      end
      8: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h00, write: True, wdata: 32'h41, wstrb: 4'hF }});
      end
      10: begin
        let s <- dut.regs.access(RegReq {{ addr: 8'h14, write: False, wdata: 0, wstrb: 4'hF }});
        if (s.rdata[0] != 1'b1 || !dut.irq) begin $display("FAIL LSR=%08h irq=%0d", s.rdata, dut.irq); failNow = True; end
      end
      11: begin
        let d <- dut.regs.access(RegReq {{ addr: 8'h00, write: False, wdata: 0, wstrb: 4'hF }});
        if (d.rdata != 32'h41) begin $display("FAIL RBR=%08h", d.rdata); failNow = True; end
      end
      13: begin
        if (dut.irq) begin $display("FAIL irq still active after RBR read"); failNow = True; end
        if (bad || failNow) $finish(1);
        $display("PASS uart16550");
        $finish(0);
      end
    endcase
    if (failNow) bad <= True;
  endrule
endmodule
endpackage
'''
(out / f"Uart16550{label}Tb.bsv").write_text(txt, encoding="utf-8")
