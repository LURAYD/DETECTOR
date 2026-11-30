/*
 * Copyright (c) 2026 Luis Gonzalez
 * SPDX-License-Identifier: Apache-2.0
 *
 * Project: In-Situ Self-Configuring Protocol Engine (ISCPE-16)
 * Target:  Tiny Tapeout Sky130 (1x1 tile, 50 MHz)
 *
 * Description:
 *   CPU-less, SRAM-less hardware protocol inference and mimicry engine.
 *   Passively observes an unknown serial wire (NRZ, PWM, synchronous SCLK+DATA,
 *   or stimulus-response pair), rejects <3-clk EMI glitches via hysteresis,
 *   auto-ranges a 4-decade prescaler (/1, /4, /16, /64), infers bit/slot timing
 *   plus frame length (1..16 bits), and accumulates bitwise invariants in-situ:
 *       STATIC_MASK = ~(ACC_AND ^ ACC_OR)
 *       STATIC_VAL  = ACC_AND
 *   In 1 clock cycle, reconfigures itself into:
 *     - RX_MATCH:   Edge-resynchronized live frame decoder & variable-bit extractor
 *     - TX_MIMIC:   Zero-gap double-buffered frame synthesizer (NRZ/PWM/Sync/Open-Drain)
 *     - AUTO_REPLY: Autonomous hardware transponder replying after learned RESP_DELAY
 *     - FUZZ:       Cycle-accurate bit-flip or +25% pulse-stretch fault injector
 */

`default_nettype none

module tt_um_lurayd_iscpe (
    input  wire [7:0] ui_in,    // HOST_DIN[7:0]: TX payload (HOST_CMD=0) or Command/Data
    output wire [7:0] uo_out,   // HOST_DOUT[7:0]: Extracted RX payload or selected reg
    input  wire [7:0] uio_in,   // [0]=WIRE_DATA, [1]=WIRE_AUX, [2]=HOST_WR, [3]=HOST_CMD
    output wire [7:0] uio_out,  // [0]=WIRE_DATA, [1]=WIRE_AUX, [4]=LEARN_DONE, [5]=RX_VALID, [6]=ERR_FLAG, [7]=TX_READY
    output wire [7:0] uio_oe,   // Bidirectional OE control
    input  wire       ena,      // Always 1 when powered
    input  wire       clk,      // System clock (50 MHz nominal)
    input  wire       rst_n     // Active-low asynchronous reset
);

  // -------------------------------------------------------------------------
  // Operating Modes (3-bit state encoding)
  // -------------------------------------------------------------------------
  localparam [2:0] MODE_IDLE          = 3'd0;
  localparam [2:0] MODE_LEARN_CAL     = 3'd1;
  localparam [2:0] MODE_LEARN_CAP     = 3'd2;
  localparam [2:0] MODE_RX_MATCH      = 3'd3;
  localparam [2:0] MODE_TX_MIMIC      = 3'd4;
  localparam [2:0] MODE_AUTO_RX       = 3'd5;
  localparam [2:0] MODE_AUTO_WAIT     = 3'd6;
  localparam [2:0] MODE_AUTO_TX       = 3'd7;

  // Learn Physical Flavors
  localparam [1:0] LTYPE_NRZ          = 2'd0;
  localparam [1:0] LTYPE_PWM          = 2'd1;
  localparam [1:0] LTYPE_NRZ_RESP     = 2'd2;
  localparam [1:0] LTYPE_SYNC_CLK     = 2'd3;

  // Host Command Opcodes (when uio_in[3] == 1'b1 and rising edge on uio_in[2])
  localparam [3:0] CMD_SEL_REG        = 4'h0;
  localparam [3:0] CMD_SET_IDLE       = 4'h1;
  localparam [3:0] CMD_START_LEARN    = 4'h2;
  localparam [3:0] CMD_MODE_RX_MATCH  = 4'h3;
  localparam [3:0] CMD_MODE_TX_MIMIC  = 4'h4;
  localparam [3:0] CMD_MODE_AUTO_REP  = 4'h5;
  localparam [3:0] CMD_FUZZ_BIT       = 4'h6;
  localparam [3:0] CMD_FUZZ_TIME      = 4'h7;
  localparam [3:0] CMD_FUZZ_OFF       = 4'h8;

  // -------------------------------------------------------------------------
  // Synchronizers & 3-Sample Hysteresis Deglitchers
  // -------------------------------------------------------------------------
  reg        sync_d0, sync_d1;
  reg  [2:0] deg_d;
  reg        clean_d, prev_d;

  reg        sync_a0, sync_a1;
  reg  [2:0] deg_a;
  reg        clean_a, prev_a;

  reg        wr_prev;
  wire       wr_pulse = uio_in[2] & ~wr_prev;
  wire       host_cmd = uio_in[3];

  wire       edge_d = (clean_d != prev_d);
  wire       edge_a = (clean_a != prev_a);

  // -------------------------------------------------------------------------
  // Prescaler & Timing Engine
  // -------------------------------------------------------------------------
  reg  [1:0] presc;
  reg  [5:0] presc_cnt;
  reg  [7:0] timer;
  reg  [7:0] since_edge;
  reg  [7:0] t_bit;
  reg  [7:0] t_split0;
  reg  [7:0] t_split1;
  reg  [7:0] resp_delay;

  wire tick_en = (presc == 2'd0) ? 1'b1 :
                 (presc == 2'd1) ? (presc_cnt[1:0] == 2'b11) :
                 (presc == 2'd2) ? (presc_cnt[3:0] == 4'hF)  :
                                   (presc_cnt[5:0] == 6'h3F);

  // -------------------------------------------------------------------------
  // In-Situ Reference Memory & Shared Datapath
  // -------------------------------------------------------------------------
  reg [15:0] acc_and;
  reg [15:0] acc_or;
  reg [15:0] shift_reg;
  reg  [7:0] rx_out_lat;
  reg  [7:0] tx_shadow;
  reg        tx_shadow_valid;

  wire [15:0] static_mask = ~(acc_and ^ acc_or);
  wire [15:0] static_val  = acc_and;

  // -------------------------------------------------------------------------
  // Control & Protocol State Registers
  // -------------------------------------------------------------------------
  reg  [2:0] mode;
  reg  [1:0] learn_type;
  reg  [3:0] frames_left;
  reg  [4:0] learned_len;
  reg  [4:0] bit_idx;
  reg  [3:0] last_act_bit;
  reg  [2:0] pay_idx;
  reg  [3:0] reg_sel;

  reg        idle_lvl;
  reg        pwm_mode;
  reg        sync_mode;
  reg        open_drain;
  reg        drive_aux_clk;
  reg        auto_resync;

  reg  [1:0] err_tol;
  reg  [1:0] err_cnt;

  reg        fuzz_en;
  reg        fuzz_inv;
  reg        fuzz_stretch;
  reg  [3:0] fuzz_bit;

  reg        learn_done;
  reg        rx_valid_flag;
  reg        err_flag;
  reg        in_frame;
  reg        first_edge_seen;
  reg        sampled_bit;
  reg        resp_captured;

  // -------------------------------------------------------------------------
  // Combinational Helper Signals
  // -------------------------------------------------------------------------
  wire [8:0] pwm_sum    = {1'b0, t_split0} + {1'b0, t_split1};
  wire [7:0] pwm_thresh = pwm_sum[8:1];

  // EOP thresholds (clamped cleanly to 8-bit timer range)
  wire [7:0] eop_nrz = (t_bit > 8'd62) ? 8'd248 : {t_bit[5:0], 2'b00};
  wire [7:0] eop_pwm = (t_bit > 8'd120) ? 8'd244 : {t_bit[6:0], 1'b0};

  // Current bit selection for TX / RX_MATCH
  wire [3:0] cur_b       = bit_idx[3:0];
  wire       cur_is_stat = static_mask[cur_b];
  wire       cur_stat_v  = static_val[cur_b];
  wire       tx_pay_bit  = shift_reg[{1'b0, pay_idx}];
  wire       tx_raw_bit  = cur_is_stat ? cur_stat_v : tx_pay_bit;
  wire       tx_bit_eff  = (fuzz_en && fuzz_inv && (cur_b == fuzz_bit)) ? ~tx_raw_bit : tx_raw_bit;

  wire [8:0] stretched_p = {1'b0, t_bit} + {3'b000, t_bit[7:2]};
  wire [7:0] tx_period   = (fuzz_en && fuzz_stretch && (cur_b == fuzz_bit)) ?
                           (stretched_p[8] ? 8'd255 : stretched_p[7:0]) : t_bit;
  wire [7:0] tx_split    = pwm_mode ? (tx_bit_eff ? t_split1 : t_split0) : {1'b0, tx_period[7:1]};

  wire       is_tx_state = (mode == MODE_TX_MIMIC) || (mode == MODE_AUTO_TX);

  // TX waveform synthesis
  wire       tx_pwm_lvl  = (timer < tx_split) ? ~idle_lvl : idle_lvl;
  wire       tx_nrz_lvl  = tx_bit_eff;
  wire       tx_line_val = in_frame ? (pwm_mode ? tx_pwm_lvl : tx_nrz_lvl) : idle_lvl;

  // Synchronous Master clock generation on WIRE_AUX when drive_aux_clk == 1
  // CPHA=0: data stable in first half (idle_lvl), active clock edge at tx_split (~idle_lvl)
  wire       aux_clk_val = (in_frame && is_tx_state) ? ((timer >= tx_split) ? ~idle_lvl : idle_lvl) : idle_lvl;

  // Effective length in LEARN_CAP (trim trailing idle bits, keep 1 stop/return bit if NRZ)
  wire [4:0] nrz_trim_len = {1'b0, last_act_bit} + 5'd2;
  wire [4:0] eff_cap_len  = (pwm_mode || sync_mode) ? bit_idx :
                            ((nrz_trim_len < bit_idx) ? nrz_trim_len : bit_idx);

  //Measured pulse/slot widths compensate the 1-clk edge_d cycle when presc == 0
  wire [7:0] pulse_w    = ((presc == 2'd0) && (timer < 8'd255))      ? (timer + 8'd1)      : timer;
  wire [7:0] slot_w     = ((presc == 2'd0) && (since_edge < 8'd255)) ? (since_edge + 8'd1) : since_edge;

  // Averaging helpers for calibration
  wire [8:0] avg_tbit   = {1'b0, t_bit}    + {1'b0, pulse_w} + 9'd1;
  wire [8:0] avg_split0 = {1'b0, t_split0} + {1'b0, pulse_w} + 9'd1;
  wire [8:0] avg_split1 = {1'b0, t_split1} + {1'b0, pulse_w} + 9'd1;
  wire [8:0] avg_slot   = {1'b0, t_bit}    + {1'b0, slot_w}  + 9'd1;
  wire [7:0] calc_resp  = (since_edge > t_split0) ? (since_edge - t_split0) : 8'd1;

  // Synchronous SCLK active sample edge (1st edge away from idle_lvl => CPHA=0)
  wire       sclk_sample = edge_a && (clean_a != idle_lvl);
  wire       tx_ready    = ~tx_shadow_valid;

  // Shared RX_MATCH bit-serial validator & variable-payload compactor (saves ~180 gates)
  wire       pwm_rx_bit  = (pulse_w >= pwm_thresh);
  wire       rx_in_bit   = pwm_mode ? pwm_rx_bit : clean_d;
  wire [7:0] pay_bit_msk = 8'd1 << pay_idx;
  wire [7:0] next_pay_lo = cur_is_stat ? shift_reg[7:0] :
                           (rx_in_bit ? (shift_reg[7:0] | pay_bit_msk) : (shift_reg[7:0] & ~pay_bit_msk));
  wire [1:0] next_err    = (cur_is_stat && (rx_in_bit != cur_stat_v)) ?
                           ((err_cnt < 2'd3) ? (err_cnt + 2'd1) : 2'd3) : err_cnt;
  wire       next_match  = (next_err <= err_tol);

  // -------------------------------------------------------------------------
  // Main Sequential Logic (100% posedge clk, async active-low rst_n)
  // -------------------------------------------------------------------------
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      sync_d0         <= 1'b1;
      sync_d1         <= 1'b1;
      deg_d           <= 3'b111;
      clean_d         <= 1'b1;
      prev_d          <= 1'b1;

      sync_a0         <= 1'b1;
      sync_a1         <= 1'b1;
      deg_a           <= 3'b111;
      clean_a         <= 1'b1;
      prev_a          <= 1'b1;

      wr_prev         <= 1'b0;

      presc           <= 2'd0;
      presc_cnt       <= 6'd0;
      timer           <= 8'd0;
      since_edge      <= 8'd0;
      t_bit           <= 8'd20;
      t_split0        <= 8'd10;
      t_split1        <= 8'd10;
      resp_delay      <= 8'd0;

      acc_and         <= 16'hFFFF;
      acc_or          <= 16'h0000;
      shift_reg       <= 16'h0000;
      rx_out_lat      <= 8'h00;
      tx_shadow       <= 8'h00;
      tx_shadow_valid <= 1'b0;

      mode            <= MODE_IDLE;
      learn_type      <= LTYPE_NRZ;
      frames_left     <= 4'd0;
      learned_len     <= 5'd8;
      bit_idx         <= 5'd0;
      last_act_bit    <= 4'd0;
      pay_idx         <= 3'd0;
      reg_sel         <= 4'd0;

      idle_lvl        <= 1'b1;
      pwm_mode        <= 1'b0;
      sync_mode       <= 1'b0;
      open_drain      <= 1'b0;
      drive_aux_clk   <= 1'b0;
      auto_resync     <= 1'b1;

      err_tol         <= 2'd0;
      err_cnt         <= 2'd0;

      fuzz_en         <= 1'b0;
      fuzz_inv        <= 1'b0;
      fuzz_stretch    <= 1'b0;
      fuzz_bit        <= 4'd0;

      learn_done      <= 1'b0;
      rx_valid_flag   <= 1'b0;
      err_flag        <= 1'b0;
      in_frame        <= 1'b0;
      first_edge_seen <= 1'b0;
      sampled_bit     <= 1'b0;
      resp_captured   <= 1'b0;
    end else begin
      // 1. Input synchronization & 3-FF hysteresis deglitching
      sync_d0 <= uio_in[0];
      sync_d1 <= sync_d0;
      deg_d   <= {deg_d[1:0], sync_d1};
      if (deg_d == 3'b111)      clean_d <= 1'b1;
      else if (deg_d == 3'b000) clean_d <= 1'b0;
      prev_d  <= clean_d;

      sync_a0 <= uio_in[1];
      sync_a1 <= sync_a0;
      deg_a   <= {deg_a[1:0], sync_a1};
      if (deg_a == 3'b111)      clean_a <= 1'b1;
      else if (deg_a == 3'b000) clean_a <= 1'b0;
      prev_a  <= clean_a;

      wr_prev <= uio_in[2];

      // Default prescaler advance
      presc_cnt <= presc_cnt + 6'd1;

      // 2. Host Write / Command Handling
      if (wr_pulse) begin
        if (host_cmd) begin
          case (ui_in[7:4])
            CMD_SEL_REG: begin
              reg_sel <= ui_in[3:0];
            end
            CMD_SET_IDLE: begin
              mode            <= MODE_IDLE;
              in_frame        <= 1'b0;
              tx_shadow_valid <= 1'b0;
              reg_sel         <= ui_in[3:0];
            end
            CMD_START_LEARN: begin
              learn_type      <= ui_in[1:0];
              frames_left     <= ({ui_in[3:2], 2'b00}) + 4'd4; // 4, 8, 12, or 0(=16)
              acc_and         <= 16'hFFFF;
              acc_or          <= 16'h0000;
              learned_len     <= 5'd0;
              resp_delay      <= 8'd0;
              resp_captured   <= 1'b0;
              learn_done      <= 1'b0;
              rx_valid_flag   <= 1'b0;
              err_flag        <= 1'b0;
              in_frame        <= 1'b0;
              first_edge_seen <= 1'b0;
              sampled_bit     <= 1'b0;
              presc           <= 2'd0;
              presc_cnt       <= 6'd0;
              timer           <= 8'd0;
              since_edge      <= 8'd0;
              bit_idx         <= 5'd0;
              if (ui_in[1:0] == LTYPE_SYNC_CLK) begin
                idle_lvl      <= clean_a; // Capture CPOL on WIRE_AUX
                pwm_mode      <= 1'b0;
                sync_mode     <= 1'b1;
                t_bit         <= 8'd16;
                t_split0      <= 8'd8;
                t_split1      <= 8'd8;
                mode          <= MODE_LEARN_CAP;
              end else begin
                idle_lvl      <= clean_d;
                pwm_mode      <= (ui_in[1:0] == LTYPE_PWM);
                sync_mode     <= 1'b0;
                t_bit         <= 8'hFF;
                t_split0      <= 8'hFF;
                t_split1      <= 8'h00;
                mode          <= MODE_LEARN_CAL;
              end
            end
            CMD_MODE_RX_MATCH: begin
              err_tol       <= ui_in[1:0];
              auto_resync   <= ui_in[2];
              in_frame      <= 1'b0;
              rx_valid_flag <= 1'b0;
              err_flag      <= 1'b0;
              timer         <= 8'd0;
              since_edge    <= 8'd0;
              presc_cnt     <= 6'd0;
              mode          <= MODE_RX_MATCH;
            end
            CMD_MODE_TX_MIMIC: begin
              open_drain    <= ui_in[0];
              drive_aux_clk <= ui_in[1];
              in_frame      <= 1'b0;
              timer         <= 8'd0;
              presc_cnt     <= 6'd0;
              mode          <= MODE_TX_MIMIC;
            end
            CMD_MODE_AUTO_REP: begin
              open_drain    <= ui_in[0];
              err_tol       <= ui_in[2:1];
              auto_resync   <= 1'b1;
              in_frame      <= 1'b0;
              rx_valid_flag <= 1'b0;
              err_flag      <= 1'b0;
              timer         <= 8'd0;
              since_edge    <= 8'd0;
              presc_cnt     <= 6'd0;
              mode          <= MODE_AUTO_RX;
            end
            CMD_FUZZ_BIT: begin
              fuzz_en      <= 1'b1;
              fuzz_inv     <= 1'b1;
              fuzz_stretch <= 1'b0;
              fuzz_bit     <= ui_in[3:0];
            end
            CMD_FUZZ_TIME: begin
              fuzz_en      <= 1'b1;
              fuzz_inv     <= 1'b0;
              fuzz_stretch <= 1'b1;
              fuzz_bit     <= ui_in[3:0];
            end
            CMD_FUZZ_OFF: begin
              fuzz_en      <= 1'b0;
              fuzz_inv     <= 1'b0;
              fuzz_stretch <= 1'b0;
            end
            default: ;
          endcase
        end else begin
          // HOST_CMD == 0: Data stream write or manual register config when IDLE
          if (mode == MODE_IDLE) begin
            case (reg_sel)
              4'd2: t_bit       <= ui_in;
              4'd3: begin
                presc       <= ui_in[7:6];
                pwm_mode    <= ui_in[5];
                learned_len <= ui_in[4:0];
              end
              4'd4: t_split0    <= ui_in;
              4'd5: t_split1    <= ui_in;
              4'd6: acc_and[7:0]  <= ui_in;
              4'd7: acc_and[15:8] <= ui_in;
              4'd8: acc_or[7:0]   <= ui_in;
              4'd9: acc_or[15:8]  <= ui_in;
              4'd10: resp_delay <= ui_in;
              4'd11: begin
                idle_lvl  <= ui_in[0];
                sync_mode <= ui_in[1];
              end
              default: begin
                tx_shadow       <= ui_in;
                tx_shadow_valid <= 1'b1;
              end
            endcase
          end else begin
            tx_shadow       <= ui_in;
            tx_shadow_valid <= 1'b1;
          end
        end
      end

      // 3. Protocol Engine FSM
      case (mode)
        // -------------------------------------------------------------------
        // LEARN PHASE 1: Timing Calibration (NRZ & PWM)
        // -------------------------------------------------------------------
        MODE_LEARN_CAL: begin
          if (!first_edge_seen) begin
            if (edge_d && (clean_d != idle_lvl)) begin
              first_edge_seen <= 1'b1;
              timer           <= 8'd0;
              since_edge      <= 8'd0;
              presc_cnt       <= 6'd0;
            end
          end else begin
            if (!pwm_mode) begin
              // --- Async NRZ Calibration ---
              if (edge_d) begin
                presc_cnt <= 6'd1;
                timer     <= 8'd0;
                if (pulse_w >= 8'd2) begin
                  if (t_bit == 8'hFF || ((pulse_w < t_bit) && ((t_bit - pulse_w) > {2'b00, t_bit[7:2]}))) begin
                    t_bit <= pulse_w;
                  end else if ((pulse_w <= (t_bit + {3'b000, t_bit[7:3]})) &&
                               (t_bit <= (pulse_w + {3'b000, t_bit[7:3]}))) begin
                    t_bit <= avg_tbit[8:1];
                  end
                  if (bit_idx < 5'd15) bit_idx <= bit_idx + 5'd1;
                end
              end else if (tick_en) begin
                if (timer == 8'd255) begin
                  if ((bit_idx == 5'd0 || t_bit > 8'd62) && (clean_d != idle_lvl) && (presc < 2'd3)) begin
                    presc           <= presc + 2'd1;
                    presc_cnt       <= 6'd0;
                    timer           <= 8'd0;
                    t_bit           <= 8'hFF;
                    bit_idx         <= 5'd0;
                    first_edge_seen <= 1'b0;
                  end
                end else begin
                  timer <= timer + 8'd1;
                end

                // Lock NRZ calibration during inter-frame idle gap after >= 6 valid pulses
                if ((bit_idx >= 5'd6) && (t_bit != 8'hFF) && (clean_d == idle_lvl) && (timer >= eop_nrz)) begin
                  if ((t_bit > 8'd62) && (presc < 2'd3)) begin
                    presc           <= presc + 2'd1;
                    presc_cnt       <= 6'd0;
                    timer           <= 8'd0;
                    t_bit           <= 8'hFF;
                    bit_idx         <= 5'd0;
                    first_edge_seen <= 1'b0;
                  end else begin
                    t_split0   <= {1'b0, t_bit[7:1]};
                    t_split1   <= {1'b0, t_bit[7:1]};
                    in_frame   <= 1'b0;
                    timer      <= 8'd0;
                    since_edge <= 8'd0;
                    mode       <= MODE_LEARN_CAP;
                  end
                end
              end
            end else begin
              // --- Async PWM Calibration ---
              if (edge_d) begin
                presc_cnt <= 6'd1;
                if (clean_d != idle_lvl) begin
                  // Start of new active pulse: slot_w holds full PWM slot period!
                  if ((slot_w >= 8'd4) && (slot_w < 8'd200)) begin
                    t_bit <= (t_bit == 8'hFF) ? slot_w : avg_slot[8:1];
                  end
                  timer      <= 8'd0;
                  since_edge <= 8'd0;
                end else begin
                  // End of active pulse: pulse_w holds active pulse width!
                  if (pulse_w >= 8'd2) begin
                    if (t_split0 == 8'hFF || ((pulse_w < t_split0) && ((t_split0 - pulse_w) > {2'b00, t_split0[7:2]})))
                      t_split0 <= pulse_w;
                    else if ((pulse_w <= (t_split0 + {2'b00, t_split0[7:2]})) &&
                             (t_split0 <= (pulse_w + {2'b00, t_split0[7:2]})))
                      t_split0 <= avg_split0[8:1];

                    if (t_split1 == 8'h00 || ((pulse_w > t_split1) && ((pulse_w - t_split1) > {2'b00, t_split1[7:2]})))
                      t_split1 <= pulse_w;
                    else if ((pulse_w <= (t_split1 + {2'b00, t_split1[7:2]})) &&
                             (t_split1 <= (pulse_w + {2'b00, t_split1[7:2]})))
                      t_split1 <= avg_split1[8:1];

                    if (bit_idx < 5'd15) bit_idx <= bit_idx + 5'd1;
                  end
                  timer <= 8'd0;
                end
              end else if (tick_en) begin
                if (timer == 8'd255) begin
                  if ((clean_d != idle_lvl) && (presc < 2'd3)) begin
                    presc           <= presc + 2'd1;
                    presc_cnt       <= 6'd0;
                    timer           <= 8'd0;
                    since_edge      <= 8'd0;
                    t_bit           <= 8'hFF;
                    t_split0        <= 8'hFF;
                    t_split1        <= 8'h00;
                    bit_idx         <= 5'd0;
                    first_edge_seen <= 1'b0;
                  end
                end else begin
                  timer <= timer + 8'd1;
                end
                if (since_edge < 8'd255) since_edge <= since_edge + 8'd1;

                if ((bit_idx >= 5'd6) && (t_bit != 8'hFF) && (clean_d == idle_lvl) && (timer >= eop_pwm)) begin
                  in_frame   <= 1'b0;
                  timer      <= 8'd0;
                  since_edge <= 8'd0;
                  mode       <= MODE_LEARN_CAP;
                end
              end
            end
          end
        end

        // -------------------------------------------------------------------
        // LEARN PHASE 2: Structural Frame & Response Latency Inference
        // -------------------------------------------------------------------
        MODE_LEARN_CAP: begin
          // Optional secondary wire response latency capture
          if ((learn_type == LTYPE_NRZ_RESP) && !resp_captured && edge_a &&
              (in_frame || (learned_len != 5'd0)) && (clean_d == idle_lvl) && (since_edge > 8'd0)) begin
            resp_delay    <= calc_resp;
            resp_captured <= 1'b1;
          end

          if (sync_mode) begin
            // --- Synchronous Clocked Capture (WIRE_AUX = SCLK) ---
            if (sclk_sample) begin
              presc_cnt  <= 6'd0;
              since_edge <= 8'd0;
              if (!in_frame) begin
                in_frame     <= 1'b1;
                shift_reg    <= {15'd0, clean_d};
                bit_idx      <= 5'd1;
                timer        <= 8'd0;
              end else begin
                if ((bit_idx == 5'd1) && (pulse_w >= 8'd2)) begin
                  t_bit    <= pulse_w;
                  t_split0 <= {1'b0, pulse_w[7:1]};
                  t_split1 <= {1'b0, pulse_w[7:1]};
                end
                if (bit_idx < 5'd16) begin
                  shift_reg[bit_idx[3:0]] <= clean_d;
                  bit_idx                 <= bit_idx + 5'd1;
                end
                timer <= 8'd0;
              end
            end else if (in_frame && tick_en) begin
              if (timer < 8'd255)      timer      <= timer + 8'd1;
              if (since_edge < 8'd255) since_edge <= since_edge + 8'd1;
              if ((clean_a == idle_lvl) && (since_edge >= eop_nrz)) begin
                in_frame <= 1'b0;
                if (bit_idx > learned_len) learned_len <= bit_idx;
                acc_and     <= acc_and & shift_reg;
                acc_or      <= acc_or  | shift_reg;
                frames_left <= frames_left - 4'd1;
                if (frames_left == 4'd1) begin
                  learn_done <= 1'b1;
                  mode       <= MODE_IDLE;
                end
              end
            end
          end else if (pwm_mode) begin
            // --- Async PWM Frame Capture ---
            if (!in_frame) begin
              if (edge_d && (clean_d != idle_lvl)) begin
                in_frame   <= 1'b1;
                shift_reg  <= 16'h0000;
                bit_idx    <= 5'd0;
                timer      <= 8'd0;
                since_edge <= 8'd0;
                presc_cnt  <= 6'd0;
              end
            end else begin
              if (edge_d) begin
                presc_cnt  <= 6'd0;
                since_edge <= 8'd0;
                if (clean_d == idle_lvl) begin
                  if (bit_idx < 5'd16) begin
                    shift_reg[bit_idx[3:0]] <= (pulse_w >= pwm_thresh);
                    bit_idx                 <= bit_idx + 5'd1;
                  end
                end
                timer <= 8'd0;
              end else if (tick_en) begin
                if (timer < 8'd255)      timer      <= timer + 8'd1;
                if (since_edge < 8'd255) since_edge <= since_edge + 8'd1;
                if ((clean_d == idle_lvl) && (since_edge >= eop_pwm)) begin
                  in_frame <= 1'b0;
                  if (bit_idx > learned_len) learned_len <= bit_idx;
                  acc_and     <= acc_and & shift_reg;
                  acc_or      <= acc_or  | shift_reg;
                  frames_left <= frames_left - 4'd1;
                  if (frames_left == 4'd1) begin
                    learn_done <= 1'b1;
                    mode       <= MODE_IDLE;
                  end
                end
              end
            end
          end else begin
            // --- Async NRZ Frame Capture ---
            if (!in_frame) begin
              if (edge_d && (clean_d != idle_lvl)) begin
                in_frame     <= 1'b1;
                shift_reg    <= idle_lvl ? 16'hFFFF : 16'h0000;
                bit_idx      <= 5'd0;
                last_act_bit <= 4'd0;
                timer        <= 8'd0;
                since_edge   <= 8'd0;
                presc_cnt    <= 6'd0;
                sampled_bit  <= 1'b0;
              end else if (tick_en && (since_edge < 8'd255)) begin
                since_edge <= since_edge + 8'd1;
              end
            end else begin
              if (edge_d) begin
                since_edge  <= 8'd0;
                presc_cnt   <= 6'd0;
                timer       <= 8'd0;
                sampled_bit <= 1'b0;
              end else if (tick_en) begin
                if (since_edge < 8'd255) since_edge <= since_edge + 8'd1;

                if (!sampled_bit && (timer >= t_split0) && (bit_idx < 5'd16)) begin
                  shift_reg[bit_idx[3:0]] <= clean_d;
                  if (clean_d != idle_lvl) last_act_bit <= bit_idx[3:0];
                  bit_idx     <= bit_idx + 5'd1;
                  sampled_bit <= 1'b1;
                end

                if ({1'b0, timer} + 9'd1 >= {1'b0, t_bit}) begin
                  timer       <= 8'd0;
                  sampled_bit <= 1'b0;
                end else begin
                  timer <= timer + 8'd1;
                end

                if (bit_idx >= 5'd16) begin
                  in_frame <= 1'b0;
                  if (eff_cap_len > learned_len) learned_len <= eff_cap_len;
                  acc_and     <= acc_and & shift_reg;
                  acc_or      <= acc_or  | shift_reg;
                  frames_left <= frames_left - 4'd1;
                  if (frames_left == 4'd1) begin
                    learn_done <= 1'b1;
                    mode       <= MODE_IDLE;
                  end
                end
              end
            end
          end
        end

        // -------------------------------------------------------------------
        // RX_MATCH & AUTO_REPLY_RX: Live Structural Validation & Extraction
        // -------------------------------------------------------------------
        MODE_RX_MATCH, MODE_AUTO_RX: begin
          if (sync_mode) begin
            if (sclk_sample) begin
              presc_cnt <= 6'd0;
              if (!in_frame) begin
                in_frame      <= 1'b1;
                rx_valid_flag <= 1'b0;
                err_flag      <= 1'b0;
                shift_reg     <= 16'h0000;
                if (static_mask[0]) begin
                  err_cnt <= (clean_d != static_val[0]) ? 2'd1 : 2'd0;
                  pay_idx <= 3'd0;
                end else begin
                  err_cnt      <= 2'd0;
                  shift_reg[0] <= clean_d;
                  pay_idx      <= 3'd1;
                end
                if (learned_len <= 5'd1) begin
                  in_frame <= 1'b0;
                  if (((static_mask[0] && (clean_d != static_val[0])) ? 2'd1 : 2'd0) <= err_tol) begin
                    rx_out_lat    <= {7'd0, static_mask[0] ? 1'b0 : clean_d};
                    rx_valid_flag <= 1'b1;
                  end else begin
                    err_flag <= 1'b1;
                  end
                end else begin
                  bit_idx <= 5'd1;
                end
              end else begin
                // Process bit_idx using shared bit-serial validator & compactor
                err_cnt        <= next_err;
                shift_reg[7:0] <= next_pay_lo;
                if (!cur_is_stat) pay_idx <= pay_idx + 3'd1;

                if (bit_idx + 5'd1 >= learned_len) begin
                  in_frame <= 1'b0;
                  if (next_match) begin
                    rx_out_lat    <= next_pay_lo;
                    rx_valid_flag <= 1'b1;
                    if (mode == MODE_AUTO_RX) begin
                      if (tx_shadow_valid) begin
                        shift_reg[7:0]  <= tx_shadow;
                        tx_shadow_valid <= 1'b0;
                      end
                      timer     <= 8'd0;
                      presc_cnt <= 6'd0;
                      if (resp_delay == 8'd0) begin
                        in_frame <= 1'b1;
                        bit_idx  <= 5'd0;
                        pay_idx  <= 3'd0;
                        mode     <= MODE_AUTO_TX;
                      end else begin
                        mode <= MODE_AUTO_WAIT;
                      end
                    end
                  end else begin
                    err_flag <= 1'b1;
                  end
                end else begin
                  bit_idx <= bit_idx + 5'd1;
                end
              end
            end
          end else if (pwm_mode) begin
            if (!in_frame) begin
              if (edge_d && (clean_d != idle_lvl)) begin
                in_frame      <= 1'b1;
                rx_valid_flag <= 1'b0;
                err_flag      <= 1'b0;
                shift_reg     <= 16'h0000;
                bit_idx       <= 5'd0;
                pay_idx       <= 3'd0;
                err_cnt       <= 2'd0;
                timer         <= 8'd0;
                presc_cnt     <= 6'd0;
              end
            end else begin
              if (edge_d) begin
                presc_cnt <= 6'd0;
                if (clean_d == idle_lvl) begin
                  // Decode PWM bit at falling/return edge of active pulse
                  err_cnt        <= next_err;
                  shift_reg[7:0] <= next_pay_lo;
                  if (!cur_is_stat) pay_idx <= pay_idx + 3'd1;

                  if (bit_idx + 5'd1 >= learned_len) begin
                    in_frame <= 1'b0;
                    if (next_match) begin
                      rx_out_lat    <= next_pay_lo;
                      rx_valid_flag <= 1'b1;
                      if (mode == MODE_AUTO_RX) begin
                        if (tx_shadow_valid) begin
                          shift_reg[7:0]  <= tx_shadow;
                          tx_shadow_valid <= 1'b0;
                        end
                        timer     <= 8'd0;
                        presc_cnt <= 6'd0;
                        mode      <= (resp_delay == 8'd0) ? MODE_AUTO_TX : MODE_AUTO_WAIT;
                        if (resp_delay == 8'd0) begin
                          in_frame <= 1'b1;
                          bit_idx  <= 5'd0;
                          pay_idx  <= 3'd0;
                        end
                      end
                    end else begin
                      err_flag <= 1'b1;
                    end
                  end else begin
                    bit_idx <= bit_idx + 5'd1;
                  end
                end
                timer <= 8'd0;
              end else if (tick_en) begin
                if (timer < 8'd255) timer <= timer + 8'd1;
                if ((clean_d == idle_lvl) && (timer >= eop_pwm)) begin
                  in_frame <= 1'b0;
                  err_flag <= 1'b1;
                end
              end
            end
          end else begin
            // --- Async NRZ RX_MATCH ---
            if (!in_frame) begin
              if (edge_d && (clean_d != idle_lvl)) begin
                in_frame      <= 1'b1;
                rx_valid_flag <= 1'b0;
                err_flag      <= 1'b0;
                shift_reg     <= 16'h0000;
                bit_idx       <= 5'd0;
                pay_idx       <= 3'd0;
                err_cnt       <= 2'd0;
                timer         <= 8'd0;
                presc_cnt     <= 6'd0;
                sampled_bit   <= 1'b0;
              end
            end else begin
              if (edge_d && auto_resync) begin
                presc_cnt   <= 6'd0;
                timer       <= 8'd0;
                sampled_bit <= 1'b0;
              end else if (tick_en) begin
                if (!sampled_bit && (timer >= t_split0)) begin
                  sampled_bit    <= 1'b1;
                  err_cnt        <= next_err;
                  shift_reg[7:0] <= next_pay_lo;
                  if (!cur_is_stat) pay_idx <= pay_idx + 3'd1;

                  if (bit_idx + 5'd1 >= learned_len) begin
                    in_frame <= 1'b0;
                    if (next_match) begin
                      rx_out_lat    <= next_pay_lo;
                      rx_valid_flag <= 1'b1;
                      if (mode == MODE_AUTO_RX) begin
                        if (tx_shadow_valid) begin
                          shift_reg[7:0]  <= tx_shadow;
                          tx_shadow_valid <= 1'b0;
                        end
                        timer     <= 8'd0;
                        presc_cnt <= 6'd0;
                        if (resp_delay == 8'd0) begin
                          in_frame <= 1'b1;
                          bit_idx  <= 5'd0;
                          pay_idx  <= 3'd0;
                          mode     <= MODE_AUTO_TX;
                        end else begin
                          mode <= MODE_AUTO_WAIT;
                        end
                      end
                    end else begin
                      err_flag <= 1'b1;
                    end
                  end else begin
                    bit_idx <= bit_idx + 5'd1;
                  end
                end

                if ({1'b0, timer} + 9'd1 >= {1'b0, t_bit}) begin
                  timer       <= 8'd0;
                  sampled_bit <= 1'b0;
                end else begin
                  timer <= timer + 8'd1;
                end
              end
            end
          end
        end

        // -------------------------------------------------------------------
        // AUTO_REPLY_WAIT: Responder Latency Countdown
        // -------------------------------------------------------------------
        MODE_AUTO_WAIT: begin
          if (tick_en) begin
            if ({1'b0, timer} + 9'd1 >= {1'b0, resp_delay}) begin
              timer     <= 8'd0;
              in_frame  <= 1'b1;
              bit_idx   <= 5'd0;
              pay_idx   <= 3'd0;
              mode      <= MODE_AUTO_TX;
            end else begin
              timer <= timer + 8'd1;
            end
          end
        end

        // -------------------------------------------------------------------
        // TX_MIMIC & AUTO_REPLY_TX: Waveform Synthesis & Zero-Gap Streaming
        // -------------------------------------------------------------------
        MODE_TX_MIMIC, MODE_AUTO_TX: begin
          if (!in_frame) begin
            if (tx_shadow_valid) begin
              shift_reg[7:0]  <= tx_shadow;
              tx_shadow_valid <= 1'b0;
              in_frame        <= 1'b1;
              bit_idx         <= 5'd0;
              pay_idx         <= 3'd0;
              timer           <= 8'd0;
              presc_cnt       <= 6'd0;
            end
          end else if (tick_en) begin
            if ({1'b0, timer} + 9'd1 >= {1'b0, tx_period}) begin
              timer <= 8'd0;
              if (!cur_is_stat) pay_idx <= pay_idx + 3'd1;

              if (bit_idx + 5'd1 >= learned_len) begin
                if (mode == MODE_AUTO_TX) begin
                  // Turnaround cleanly back to autonomous listener without self-triggering!
                  in_frame <= 1'b0;
                  sync_d0  <= idle_lvl;
                  sync_d1  <= idle_lvl;
                  deg_d    <= {3{idle_lvl}};
                  clean_d  <= idle_lvl;
                  prev_d   <= idle_lvl;
                  mode     <= MODE_AUTO_RX;
                end else if (tx_shadow_valid) begin
                  // Zero-gap back-to-back streaming reload!
                  shift_reg[7:0]  <= tx_shadow;
                  tx_shadow_valid <= 1'b0;
                  bit_idx         <= 5'd0;
                  pay_idx         <= 3'd0;
                end else begin
                  in_frame <= 1'b0;
                end
              end else begin
                bit_idx <= bit_idx + 5'd1;
              end
            end else begin
              timer <= timer + 8'd1;
            end
          end
        end

        default: ;
      endcase
    end
  end

  // -------------------------------------------------------------------------
  // Output Readout Multiplexer (uo_out[7:0])
  // -------------------------------------------------------------------------
  reg [7:0] dout_mux;
  always @(*) begin
    case (reg_sel)
      4'd0:  dout_mux = rx_out_lat;
      4'd1:  dout_mux = {tx_ready, err_flag, rx_valid_flag, learn_done, pwm_mode, sync_mode, idle_lvl, in_frame};
      4'd2:  dout_mux = t_bit;
      4'd3:  dout_mux = {presc, pwm_mode, learned_len};
      4'd4:  dout_mux = t_split0;
      4'd5:  dout_mux = t_split1;
      4'd6:  dout_mux = static_mask[7:0];
      4'd7:  dout_mux = static_mask[15:8];
      4'd8:  dout_mux = static_val[7:0];
      4'd9:  dout_mux = static_val[15:8];
      4'd10: dout_mux = resp_delay;
      4'd11: dout_mux = shift_reg[7:0];
      default: dout_mux = rx_out_lat;
    endcase
  end
  assign uo_out = dout_mux;

  // -------------------------------------------------------------------------
  // Bidirectional Pin Drive & OE Control (uio_out[7:0], uio_oe[7:0])
  // -------------------------------------------------------------------------
  wire drive_data_en = is_tx_state && (in_frame || (mode == MODE_TX_MIMIC));
  wire wire_data_out = open_drain ? 1'b0 : tx_line_val;
  wire wire_data_oe  = drive_data_en ? (open_drain ? ~tx_line_val : 1'b1) : 1'b0;

  wire wire_aux_oe   = is_tx_state && drive_aux_clk;
  wire wire_aux_out  = wire_aux_oe ? aux_clk_val : 1'b0;

  assign uio_out = {tx_ready, err_flag, rx_valid_flag, learn_done, 2'b00, wire_aux_out, wire_data_out};
  assign uio_oe  = {4'b1111, 2'b00, wire_aux_oe, wire_data_oe};

  // Suppress unused input/LSB warnings cleanly for Verilator / OpenLane linter
  wire _unused = &{ena, uio_in[7:4], pwm_sum[0], avg_tbit[0], avg_split0[0], avg_split1[0], avg_slot[0], 1'b0};

endmodule
