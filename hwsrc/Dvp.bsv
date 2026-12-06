package Dvp;

import Vector::*;
import RegIf::*;
import DvpRegs::*;

typedef struct {
  Bool roi;
  Bool pack32;
} DvpCfg;

interface DvpPins#(numeric type dataWidth);
  (* always_ready, always_enabled, prefix = "" *)
  method Action cam((* port = "pclk" *)  Bit#(1)         pclk,
                    (* port = "vsync" *) Bit#(1)         vsync,
                    (* port = "href" *)  Bit#(1)         href,
                    (* port = "data" *)  Bit#(dataWidth) data);
endinterface

interface DvpIfc#(numeric type aw, numeric type dw, numeric type dataWidth, numeric type fifoDepth);
  interface RegIf#(aw, dw)         regs;
  interface DvpPins#(dataWidth)    cam;
  (* always_ready *) method Bool   irq;
endinterface

module mkDvp#(DvpCfg cfg)(DvpIfc#(aw, dw, dataWidth, fifoDepth))
    provisos (Mul#(TDiv#(dw, 8), 8, dw), Add#(_a, 8, aw),
              Add#(_b, 1, dw), Add#(_c, 8, dw), Add#(_d, 16, dw), Add#(_e, 32, dw),
              Add#(_f, dataWidth, 16), Add#(_g, dataWidth, 32));

  DvpRegsIfc#(aw, dw) r <- mkDvpRegs;

  Vector#(fifoDepth, Reg#(Bit#(32))) fifo <- replicateM(mkReg(0));
  Reg#(UInt#(6))  wrPtr    <- mkReg(0);
  Reg#(UInt#(6))  rdPtr    <- mkReg(0);
  Reg#(UInt#(6))  cntR     <- mkReg(0);

  Reg#(Bit#(1))   prevPclk <- mkReg(0);
  Reg#(Bool)      prevVs   <- mkReg(False);
  Reg#(Bool)      prevHs   <- mkReg(False);
  Reg#(Bit#(16))  xPos     <- mkReg(0);
  Reg#(Bit#(16))  yPos     <- mkReg(0);
  Reg#(Bit#(32))  pixCntR  <- mkReg(0);
  Reg#(Bit#(32))  lineCntR <- mkReg(0);

  Reg#(UInt#(2))  packIdx  <- mkReg(0);
  Reg#(Bit#(8))   b0       <- mkReg(0);
  Reg#(Bit#(8))   b1       <- mkReg(0);
  Reg#(Bit#(8))   b2       <- mkReg(0);
  Reg#(Bit#(16))  w0       <- mkReg(0);

  Reg#(Bool)      frameEv  <- mkReg(False);
  Reg#(Bool)      ovfEv    <- mkReg(False);

  Reg#(Bool)      clrPend[2] <- mkCReg(2, False);
  Reg#(Bool)      popPend[2] <- mkCReg(2, False);
  Reg#(Bool)      injPend[2] <- mkCReg(2, False);

  Wire#(Bit#(1))         camPclk <- mkBypassWire;
  Wire#(Bit#(1))         camVs   <- mkBypassWire;
  Wire#(Bit#(1))         camHs   <- mkBypassWire;
  Wire#(Bit#(dataWidth)) camDat  <- mkBypassWire;

  rule mark;
    if (r.ctrl_fifo_clr_wr && r.ctrl_fifo_clr_wr_val == 1) clrPend[1] <= True;
    if (r.fifo_pop_wr      && r.fifo_pop_wr_val      == 1) popPend[1] <= True;
    if (r.irq_set_wr       && r.irq_set_wr_val       == 1) injPend[1] <= True;
  endrule

  rule show;
    Bit#(8) dwBits = fromInteger(valueOf(dataWidth));
    r.pixel_in((cntR == 0) ? 32'h0 : (fifo[rdPtr])._read);
    r.pix_cnt_in(pixCntR);
    r.line_cnt_in(lineCntR);
    r.sts_fifo_cnt_in(extend(pack(cntR)));
    r.sts_fifo_empty_in(pack(cntR == 0));
    r.sts_fifo_full_in(pack(cntR >= fromInteger(valueOf(fifoDepth))));
    if (frameEv || injPend[0]) r.sts_frame_done_set(1);
    if (ovfEv) r.sts_fifo_ovf_set(1);
    r.arch_id_in(32'h0500_0003);
    r.cap_in({22'b0, dwBits, pack(cfg.pack32), pack(cfg.roi)});
    r.version_in(32'h0001_0000);
  endrule

  rule step;
    Bool nFrame = False;
    Bool nOvf   = False;
    UInt#(6) depth = fromInteger(valueOf(fifoDepth));

    if (clrPend[0]) begin
      wrPtr   <= 0;
      rdPtr   <= 0;
      cntR    <= 0;
      packIdx <= 0;
      pixCntR <= 0;
      lineCntR <= 0;
    end else begin
      Bool doPop = popPend[0] && (cntR > 0);
      Bool doPush = False;
      Bit#(32) pushWord = 0;

      if (r.ctrl_en == 1) begin
        Bool pclkRise = (prevPclk == 0) && (camPclk == 1);
        prevPclk <= camPclk;
        if (pclkRise) begin
          Bool vsAct = (camVs != r.ctrl_vs_pol);
          Bool hsAct = (camHs != r.ctrl_hs_pol);
          Bit#(16) nx    = xPos;
          Bit#(16) ny    = yPos;
          Bit#(32) npix  = pixCntR;
          Bit#(32) nline = lineCntR;
          UInt#(2) npk   = packIdx;

          if (!prevVs && vsAct) begin
            nx = 0; ny = 0; npix = 0; nline = 0; npk = 0;
          end else if (prevVs && !vsAct) begin
            nFrame = True;
            npk    = 0;
          end

          if (vsAct) begin
            if (hsAct) begin
              Bool inRoi = !(cfg.roi && r.ctrl_roi_en == 1) ||
                           (nx >= r.roi_x_x0 && nx <= r.roi_x_x1 &&
                            ny >= r.roi_y_y0 && ny <= r.roi_y_y1);
              nx = nx + 1;
              if (inRoi) begin
                npix = npix + 1;
                if (cfg.pack32 && r.ctrl_pack_en == 1) begin
                  if (valueOf(dataWidth) == 8) begin
                    Bit#(32) cam32 = zeroExtend(camDat);
                    Bit#(8) db = cam32[7:0];
                    case (npk)
                      0: begin b0 <= db; npk = 1; end
                      1: begin b1 <= db; npk = 2; end
                      2: begin b2 <= db; npk = 3; end
                      3: begin doPush = True; pushWord = {db, b2, b1, b0}; npk = 0; end
                    endcase
                  end else begin
                    Bit#(16) dw16 = zeroExtend(camDat);
                    if (npk == 0) begin
                      w0  <= dw16;
                      npk = 1;
                    end else begin
                      doPush   = True;
                      pushWord = {dw16, w0};
                      npk      = 0;
                    end
                  end
                end else begin
                  doPush   = True;
                  pushWord = zeroExtend(camDat);
                end
              end
            end else if (prevHs) begin
              nx    = 0;
              ny    = ny + 1;
              nline = nline + 1;
            end
          end else begin
            nx = 0;
            ny = 0;
          end
          xPos     <= nx;
          yPos     <= ny;
          pixCntR  <= npix;
          lineCntR <= nline;
          packIdx  <= npk;
          prevVs   <= vsAct;
          prevHs   <= hsAct;
        end
      end else begin
        prevPclk <= 0;
        prevVs   <= False;
        prevHs   <= False;
        xPos     <= 0;
        yPos     <= 0;
        packIdx  <= 0;
      end

      Bool canPush = doPush && (cntR < depth || doPop);
      if (doPush && !canPush) nOvf = True;

      if (canPush) begin
        (fifo[wrPtr])._write(pushWord);
        wrPtr <= (wrPtr + 1 >= depth) ? 0 : (wrPtr + 1);
      end
      if (doPop) begin
        rdPtr <= (rdPtr + 1 >= depth) ? 0 : (rdPtr + 1);
      end
      if (canPush && !doPop) cntR <= cntR + 1;
      else if (!canPush && doPop) cntR <= cntR - 1;
    end

    frameEv    <= nFrame;
    ovfEv      <= nOvf;
    clrPend[0] <= False;
    popPend[0] <= False;
    injPend[0] <= False;
  endrule

  interface regs = r.regs;

  interface DvpPins cam;
    method Action cam(Bit#(1) pclk, Bit#(1) vsync, Bit#(1) href, Bit#(dataWidth) data);
      camPclk <= pclk;
      camVs   <= vsync;
      camHs   <= href;
      camDat  <= data;
    endmethod
  endinterface

  method Bool irq = (r.ctrl_irq_en == 1) && ((r.sts_frame_done == 1) || (r.sts_fifo_ovf == 1));
endmodule

endpackage
