"""dvp 的行为测试台：4x2 原生抓帧、32-bit 像素打包、ROI 硬件裁剪、极性反转、FIFO 溢出与软清零、IRQ_SET。"""
import json
import pathlib
import sys

out = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else ".")
out.mkdir(parents=True, exist_ok=True)
cfg = json.loads(sys.argv[2]) if len(sys.argv) > 2 else {}
label = cfg.get("label", "")
k = cfg.get("knobs", {})
dw = int(k.get("dataWidth", 8))
fd = int(k.get("fifoDepth", 8))
roi = bool(k.get("roi", True))
pack32 = bool(k.get("pack32", True))
cap_val = (dw << 2) | (int(pack32) << 1) | int(roi)
pack_word = 0x14131211 if dw == 8 else 0x00120011

pack_seq = ""
if pack32:
    pack_seq = f'''
    // 2. Packed 32-bit mode
    wr(8'h00, 32'h0000_0040); // fifo_clr
    wr(8'h18, 32'h0000_0C00);
    wr(8'h00, 32'h0000_0023); // en=1, irq_en=1, pack_en=1
    sendFrame(4, 1, 0, 0, 8'h11);
    rd(8'h18); chk("pack_frame_done", (rv >> 10) & 1, 1);
    rd(8'h0C); chk("packed_word", rv, 32'h{pack_word:08X});
    wr(8'h1C, 1);
    '''

roi_seq = ""
if roi:
    roi_seq = '''
    // 3. ROI crop: 6x4 frame with x=[1..3], y=[1..2] -> 6 interior pixels
    wr(8'h00, 32'h0000_0040);
    wr(8'h18, 32'h0000_0C00);
    wr(8'h04, 32'h0003_0001); // x0=1, x1=3
    wr(8'h08, 32'h0002_0001); // y0=1, y1=2
    wr(8'h00, 32'h0000_0013); // en=1, irq_en=1, roi_en=1
    sendFrame(6, 4, 0, 0, 8'h00);
    rd(8'h10); chk("roi_pix_cnt", rv, 6);
    rd(8'h0C); chk("roi_pix0", rv, 32'h0000_0007); // y=1,x=1 => 1*6+1 = 7
    wr(8'h1C, 1);
    delay(1);
    rd(8'h0C); chk("roi_pix1", rv, 32'h0000_0008);
    '''

txt = f'''package Dvp{label}Tb;

import StmtFSM::*;
import RegIf::*;
import Dvp::*;

(* synthesize *)
module mkDvp{label}Tb(Empty);
  DvpIfc#(8, 32, {dw}, {fd}) dut <- mkDvp(DvpCfg {{
    roi: {str(roi).title()},
    pack32: {str(pack32).title()}
  }});

  Reg#(Bit#(1))    pclkR  <- mkReg(0);
  Reg#(Bit#(1))    vsR    <- mkReg(0);
  Reg#(Bit#(1))    hsR    <- mkReg(0);
  Reg#(Bit#({dw})) datR   <- mkReg(0);

  rule drive_cam;
    dut.cam.cam(pclkR, vsR, hsR, datR);
  endrule

  Reg#(Bit#(32)) rv  <- mkReg(0);
  Reg#(Bool)     bad <- mkReg(False);
  Reg#(UInt#(8)) fx  <- mkReg(0);
  Reg#(UInt#(8)) fy  <- mkReg(0);
  Reg#(Bit#(32)) cyc <- mkReg(0);

  function Action wr(Bit#(8) a, Bit#(32) v) = action
    let _ <- dut.regs.access(RegReq {{ addr: a, write: True, wdata: v, wstrb: 4'hF }});
  endaction;
  function Action rd(Bit#(8) a) = action
    let x <- dut.regs.access(RegReq {{ addr: a, write: False, wdata: 0, wstrb: 4'hF }});
    rv <= x.rdata;
  endaction;
  function Action chk(String what, Bit#(32) got, Bit#(32) want) = action
    if (got != want) begin
      $display("FAIL %s: got %08h want %08h", what, got, want);
      bad <= True;
    end
  endaction;

  function Stmt pulseClk = seq
    pclkR <= 0;
    pclkR <= 1;
    pclkR <= 0;
  endseq;

  function Stmt sendFrame(UInt#(8) w, UInt#(8) h, Bit#(1) vpol, Bit#(1) hpol, Bit#(8) baseVal) = seq
    action vsR <= ~vpol; hsR <= hpol; datR <= 0; endaction
    pulseClk;
    for (fy <= 0; fy < h; fy <= fy + 1) seq
      for (fx <= 0; fx < w; fx <= fx + 1) seq
        action
          hsR <= ~hpol;
          datR <= zeroExtend(baseVal + pack(fy) * pack(w) + pack(fx));
        endaction
        pulseClk;
      endseq
      hsR <= hpol;
      pulseClk;
    endseq
    vsR <= vpol;
    pulseClk;
  endseq;

  Stmt test = seq
    rd(8'hF4); chk("arch_id", rv, 32'h0500_0003);
    rd(8'hF8); chk("cap", rv, 32'h{cap_val:08X});
    rd(8'hFC); chk("version", rv, 32'h0001_0000);

    // 1. 4x2 raw frame capture
    wr(8'h00, 32'h0000_0003); // en=1, irq_en=1
    sendFrame(4, 2, 0, 0, 8'h20);
    rd(8'h10); chk("raw_pix_cnt", rv, 8);
    rd(8'h14); chk("raw_line_cnt", rv, 2);
    rd(8'h18); chk("raw_frame_done", (rv >> 10) & 1, 1);
    rd(8'h0C); chk("raw_p0", rv, 32'h0000_0020);
    wr(8'h1C, 1);
    delay(1);
    rd(8'h0C); chk("raw_p1", rv, 32'h0000_0021);
{pack_seq}{roi_seq}
    // 4. Inverted polarity (vs_pol=1, hs_pol=1)
    wr(8'h00, 32'h0000_0040);
    wr(8'h18, 32'h0000_0C00);
    wr(8'h00, 32'h0000_000F); // en=1, irq_en=1, vs_pol=1, hs_pol=1
    sendFrame(2, 1, 1, 1, 8'hA0);
    rd(8'h10); chk("pol_pix_cnt", rv, 2);
    rd(8'h0C); chk("pol_p0", rv, 32'h0000_00A0);

    // 5. FIFO overflow + soft clear
    wr(8'h00, 32'h0000_0040);
    wr(8'h18, 32'h0000_0C00);
    wr(8'h00, 32'h0000_0003);
    sendFrame({fd + 2}, 1, 0, 0, 8'h01);
    rd(8'h18);
    chk("fifo_full", (rv >> 9) & 1, 1);
    chk("fifo_ovf", (rv >> 11) & 1, 1);
    wr(8'h00, 32'h0000_0040); // clr
    delay(1);
    rd(8'h18); chk("fifo_empty", (rv >> 8) & 1, 1);

    // 6. IRQ_SET + irq_en=0 masking
    wr(8'h18, 32'h0000_0C00);
    chk("irq low", zeroExtend(pack(dut.irq)), 0);
    wr(8'h20, 1);
    delay(1);
    chk("irq masked", zeroExtend(pack(dut.irq)), 0);
    wr(8'h00, 32'h0000_0002); // irq_en=1
    chk("irq high", zeroExtend(pack(dut.irq)), 1);
    wr(8'h18, 32'h0000_0C00);
    chk("irq cleared", zeroExtend(pack(dut.irq)), 0);
  endseq;

  FSM fsm <- mkFSM(test);
  Reg#(Bool) started <- mkReg(False);

  rule go (!started);
    started <= True;
    fsm.start;
  endrule

  rule tick;
    cyc <= cyc + 1;
    if (cyc > 200000) begin
      $display("TIMEOUT");
      $finish(1);
    end
  endrule

  rule fin (started && fsm.done);
    if (bad) $display("FAILED");
    else $display("PASS dvp dw={dw} fd={fd} roi={roi} pack32={pack32}");
    $finish(bad ? 1 : 0);
  endrule
endmodule

endpackage
'''
(out / f"Dvp{label}Tb.bsv").write_text(txt, encoding="utf-8")
print(f"  dvp 行为测试台就位：dw={dw} fd={fd} roi={roi} pack32={pack32}")
