/*
 * Copyright (c) 2026 Luis Gonzalez
 * SPDX-License-Identifier: Apache-2.0
 *
 * Project: In-Situ Self-Configuring Protocol Engine (ISCPE-10 Ring)
 * Target:  Tiny Tapeout Sky130 (1x1 tile, 50 MHz)
 */

`default_nettype none

module tt_um_lurayd_iscpe (
    input  wire [7:0] ui_in,    // HOST_DIN[7:0]
    output wire [7:0] uo_out,   // HOST_DOUT[7:0]
    input  wire [7:0] uio_in,   // [0]=WIRE_DATA, [1]=WIRE_AUX, [2]=HOST_WR, [3]=HOST_CMD
    output wire [7:0] uio_out,  // [0]=WIRE_DATA, [1]=WIRE_AUX, [4]=LEARN_DONE, [5]=RX_VALID, [6]=ERR_FLAG, [7]=TX_READY
    output wire [7:0] uio_oe,   // Bidirectional OE
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);

  localparam [2:0] MODE_IDLE      = 3'd0;
  localparam [2:0] MODE_LEARN_CAL = 3'd1;
  localparam [2:0] MODE_LEARN_CAP = 3'd2;
  localparam [2:0] MODE_RX_MATCH  = 3'd3;
  localparam [2:0] MODE_TX_MIMIC  = 3'd4;
  localparam [2:0] MODE_AUTO_RX   = 3'd5;
  localparam [2:0] MODE_AUTO_WAIT = 3'd6;
  localparam [2:0] MODE_AUTO_TX   = 3'd7;

  localparam [1:0] LTYPE_NRZ      = 2'd0;
  localparam [1:0] LTYPE_PWM      = 2'd1;
  localparam [1:0] LTYPE_NRZ_RESP = 2'd2;
  localparam [1:0] LTYPE_SYNC_CLK = 2'd3;

  localparam [3:0] CMD_SEL_REG       = 4'h0;
  localparam [3:0] CMD_SET_IDLE      = 4'h1;
  localparam [3:0] CMD_START_LEARN   = 4'h2;
  localparam [3:0] CMD_MODE_RX_MATCH = 4'h3;
  localparam [3:0] CMD_MODE_TX_MIMIC = 4'h4;
  localparam [3:0] CMD_MODE_AUTO_REP = 4'h5;
  localparam [3:0] CMD_FUZZ_BIT      = 4'h6;
  localparam [3:0] CMD_FUZZ_OFF      = 4'h8;

  // Synchronizers & 3-sample hysteresis deglitcher on WIRE_DATA
  reg       sync_d0, sync_d1;
  reg [1:0] deg_d;
  reg       clean_d, prev_d;
  reg       sync_a0, clean_a, prev_a;
  reg       wr_prev;

  wire      wr_pulse = uio_in[2] & ~wr_prev;
  wire      host_cmd = uio_in[3];
  wire      edge_d   = (clean_d != prev_d);
  wire      edge_a   = (clean_a != prev_a);

  // 6-bit timing engine + 2-bit auto-prescaler (/1, /2, /8, /32)
  reg [1:0] presc;
  reg [4:0] presc_cnt;
  reg [5:0] timer;
  reg [5:0] t_bit;
  reg [5:0] t_split0;
  reg [5:0] t_split1;

  wire tick_en = (presc == 2'd0) ? 1'b1 :
                 (presc == 2'd1) ? presc_cnt[0] :
                 (presc == 2'd2) ? (&presc_cnt[2:0]) :
                                   (&presc_cnt);

  // Nearest-neighbor 10-bit rotating invariant rings (ZERO crossbar / mux trees!)
  reg  [9:0] acc_and;
  reg  [9:0] acc_or;
  reg  [7:0] pay_sr;
  reg  [7:0] rx_out_lat;
  reg  [7:0] tx_shadow;
  reg        tx_shadow_valid;

  reg  [2:0] mode;
  reg  [1:0] learn_type;
  reg  [1:0] frames_left;
  reg        len8_mode;     // 0 = 10-bit frame ring, 1 = 8-bit frame ring
  reg  [3:0] bit_idx;
  reg  [1:0] reg_sel;

  reg        idle_lvl;
  reg        pwm_mode;
  reg        sync_mode;
  reg        open_drain;
  reg        drive_aux_clk;
  reg        auto_resync;
  reg        err_tol;
  reg        err_cnt;
  reg        fuzz_en;
  reg  [2:0] fuzz_bit;

  reg        learn_done;
  reg        rx_valid_flag;
  reg        err_flag;
  reg        in_frame;
  reg        first_edge_seen;
  reg        resp_captured;

  wire       is_cap_mode = (mode == MODE_LEARN_CAP);
  wire       is_tx_state = (mode == MODE_TX_MIMIC) || (mode == MODE_AUTO_TX);
  wire       is_rx_group = is_cap_mode || (mode == MODE_RX_MATCH) || (mode == MODE_AUTO_RX);

  // Local 1-bit invariant readout from ring head [0] (ZERO 10:1 muxes!)
  wire       cur_is_stat = ~(acc_and[0] ^ acc_or[0]);
  wire       cur_stat_v  = acc_and[0];
  wire [7:0] static_mask_lo = ~(acc_and[7:0] ^ acc_or[7:0]);

  wire [5:0] timer_inc   = (&timer) ? 6'h3F : (timer + 6'd1);
  wire [5:0] pulse_w     = (presc == 2'd0) ? timer_inc : timer;
  wire       pulse_ge3   = (|pulse_w[5:2]) || (&pulse_w[1:0]);
  wire [5:0] t_half      = {1'b0, t_bit[5:1]};
  wire [5:0] eop_ticks   = t_bit[5] ? 6'd60 : {t_bit[4:0], 1'b0};
  wire       at_eop      = (timer == eop_ticks);

  wire       tx_raw_bit  = cur_is_stat ? cur_stat_v : pay_sr[0];
  wire       tx_bit_eff  = (fuzz_en && (bit_idx == {1'b0, fuzz_bit})) ? ~tx_raw_bit : tx_raw_bit;
  wire [5:0] tx_split    = pwm_mode ? (tx_bit_eff ? t_split1 : t_split0) : t_split0;

  wire [5:0] active_lim  = (mode == MODE_AUTO_WAIT) ? t_split1 : t_bit;
  wire       timer_done  = (timer_inc == active_lim);

  // Single 6-bit '<' comparator shared across the entire ASIC
  wire [5:0] cmp_lhs     = is_tx_state ? timer : pulse_w;
  wire [5:0] cmp_rhs     = is_tx_state ? tx_split :
                           ((mode == MODE_LEARN_CAL) ? (pwm_mode ? t_split0 : t_bit) : t_half);
  wire       cmp_lt      = (cmp_lhs < cmp_rhs);

  wire       tx_line_val = in_frame ? (pwm_mode ? (cmp_lt ? ~idle_lvl : idle_lvl) : tx_bit_eff) : idle_lvl;
  wire       aux_clk_val = (in_frame && is_tx_state) ? (cmp_lt ? idle_lvl : ~idle_lvl) : idle_lvl;

  wire       sclk_sample = edge_a && (clean_a != idle_lvl);
  wire       sof_ev      = sync_mode ? sclk_sample : (edge_d && (clean_d != idle_lvl));
  wire       sample_ev   = sync_mode ? sclk_sample :
                           pwm_mode  ? (edge_d && (clean_d == idle_lvl)) :
                                       (tick_en && (timer == t_split0));
  wire       rx_bit_val  = pwm_mode  ? ~cmp_lt : clean_d;

  wire [3:0] target_len   = len8_mode ? 4'd8 : 4'd10;
  wire [3:0] bit_idx_inc  = bit_idx + 4'd1;
  wire       at_frame_end = (bit_idx_inc == target_len);

  // Ring step control: rotates 1 bit on every sampled/transmitted bit
  wire       rx_step_Now  = is_rx_group && ((in_frame && sample_ev) || (!in_frame && sof_ev && sync_mode));
  wire       tx_step_now  = is_tx_state && in_frame && tick_en && timer_done;
  wire       ring_step    = rx_step_Now || tx_step_now;
  wire       in_bit_sync  = (!in_frame && sync_mode) ? clean_d : rx_bit_val;
  wire       and_fb       = is_cap_mode ? (acc_and[0] & in_bit_sync) : acc_and[0];
  wire       or_fb        = is_cap_mode ? (acc_or[0]  | in_bit_sync) : acc_or[0];

  wire       stat_err_now = cur_is_stat && (in_bit_sync != cur_stat_v);
  wire       next_err_cnt = err_cnt | stat_err_now;
  wire       frame_ok     = !(err_cnt && stat_err_now) && (!next_err_cnt || err_tol);
  wire [7:0] next_pay_sr  = cur_is_stat ? pay_sr : {in_bit_sync, pay_sr[7:1]};
  wire       tx_ready     = ~tx_shadow_valid;

  always @(posedge clk) begin
    if (!rst_n) begin
      sync_d0         <= 1'b1;
      sync_d1         <= 1'b1;
      deg_d           <= 2'b11;
      clean_d         <= 1'b1;
      prev_d          <= 1'b1;
      sync_a0         <= 1'b1;
      clean_a         <= 1'b1;
      prev_a          <= 1'b1;
      wr_prev         <= 1'b0;

      presc           <= 2'd0;
      presc_cnt       <= 5'd0;
      timer           <= 6'd0;
      t_bit           <= 6'd20;
      t_split0        <= 6'd10;
      t_split1        <= 6'd0;

      acc_and         <= 10'h3FF;
      acc_or          <= 10'h000;
      pay_sr          <= 8'h00;
      rx_out_lat      <= 8'h00;
      tx_shadow       <= 8'h00;
      tx_shadow_valid <= 1'b0;

      mode            <= MODE_IDLE;
      learn_type      <= LTYPE_NRZ;
      frames_left     <= 2'd0;
      len8_mode       <= 1'b0;
      bit_idx         <= 4'd0;
      reg_sel         <= 2'd0;

      idle_lvl        <= 1'b1;
      pwm_mode        <= 1'b0;
      sync_mode       <= 1'b0;
      open_drain      <= 1'b0;
      drive_aux_clk   <= 1'b0;
      auto_resync     <= 1'b1;
      err_tol         <= 1'b0;
      err_cnt         <= 1'b0;
      fuzz_en         <= 1'b0;
      fuzz_bit        <= 3'd0;

      learn_done      <= 1'b0;
      rx_valid_flag   <= 1'b0;
      err_flag        <= 1'b0;
      in_frame        <= 1'b0;
      first_edge_seen <= 1'b0;
      resp_captured   <= 1'b0;
    end else begin
      sync_d0 <= uio_in[0];
      sync_d1 <= sync_d0;
      deg_d   <= {deg_d[0], sync_d1};
      if ({deg_d, sync_d1} == 3'b111)      clean_d <= 1'b1;
      else if ({deg_d, sync_d1} == 3'b000) clean_d <= 1'b0;
      prev_d  <= clean_d;

      sync_a0 <= uio_in[1];
      clean_a <= sync_a0;
      prev_a  <= clean_a;

      wr_prev   <= uio_in[2];
      presc_cnt <= presc_cnt + 5'd1;

      // Nearest-neighbor ring update
      if (wr_pulse && host_cmd && (ui_in[7:4] == CMD_START_LEARN)) begin
        acc_and <= 10'h3FF;
        acc_or  <= 10'h000;
      end else if (ring_step) begin
        acc_and <= len8_mode ? {acc_and[9:8], and_fb, acc_and[7:1]} : {and_fb, acc_and[9:1]};
        acc_or  <= len8_mode ? {acc_or[9:8],  or_fb,  acc_or[7:1]}  : {or_fb,  acc_or[9:1]};
      end

      if (wr_pulse) begin
        if (host_cmd) begin
          case (ui_in[7:4])
            CMD_SEL_REG: reg_sel <= ui_in[1:0];
            CMD_SET_IDLE: begin
              mode            <= MODE_IDLE;
              in_frame        <= 1'b0;
              tx_shadow_valid <= 1'b0;
              reg_sel         <= ui_in[1:0];
            end
            CMD_START_LEARN: begin
              learn_type      <= ui_in[1:0];
              len8_mode       <= ui_in[3]; // 0 = 10-bit frame, 1 = 8-bit frame
              frames_left     <= 2'd0;
              resp_captured   <= 1'b0;
              learn_done      <= 1'b0;
              rx_valid_flag   <= 1'b0;
              err_flag        <= 1'b0;
              in_frame        <= 1'b0;
              first_edge_seen <= 1'b0;
              presc           <= 2'd0;
              presc_cnt       <= 5'd0;
              timer           <= 6'd0;
              bit_idx         <= 4'd0;
              if (ui_in[1:0] == LTYPE_SYNC_CLK) begin
                idle_lvl  <= clean_a;
                pwm_mode  <= 1'b0;
                sync_mode <= 1'b1;
                t_bit     <= 6'd16;
                t_split0  <= 6'd8;
                t_split1  <= 6'd0;
                mode      <= MODE_LEARN_CAP;
              end else begin
                idle_lvl  <= clean_d;
                pwm_mode  <= (ui_in[1:0] == LTYPE_PWM);
                sync_mode <= 1'b0;
                t_bit     <= 6'h3F;
                t_split0  <= 6'h3F;
                t_split1  <= 6'h00;
                mode      <= MODE_LEARN_CAL;
              end
            end
            CMD_MODE_RX_MATCH: begin
              err_tol       <= ui_in[0];
              auto_resync   <= ui_in[2];
              in_frame      <= 1'b0;
              rx_valid_flag <= 1'b0;
              err_flag      <= 1'b0;
              timer         <= 6'd0;
              presc_cnt     <= 5'd0;
              bit_idx       <= 4'd0;
              mode          <= MODE_RX_MATCH;
            end
            CMD_MODE_TX_MIMIC: begin
              open_drain    <= ui_in[0];
              drive_aux_clk <= ui_in[1];
              in_frame      <= 1'b0;
              timer         <= 6'd0;
              presc_cnt     <= 5'd0;
              bit_idx       <= 4'd0;
              mode          <= MODE_TX_MIMIC;
            end
            CMD_MODE_AUTO_REP: begin
              open_drain    <= ui_in[0];
              err_tol       <= ui_in[1];
              auto_resync   <= 1'b1;
              in_frame      <= 1'b0;
              rx_valid_flag <= 1'b0;
              err_flag      <= 1'b0;
              timer         <= 6'd0;
              presc_cnt     <= 5'd0;
              bit_idx       <= 4'd0;
              mode          <= MODE_AUTO_RX;
            end
            CMD_FUZZ_BIT: begin
              fuzz_en  <= 1'b1;
              fuzz_bit <= ui_in[2:0];
            end
            CMD_FUZZ_OFF: begin
              fuzz_en <= 1'b0;
            end
            default: ;
          endcase
        end else begin
          tx_shadow       <= ui_in;
          tx_shadow_valid <= 1'b1;
        end
      end else if (mode == MODE_LEARN_CAL) begin
        if (!first_edge_seen) begin
          if (edge_d && (clean_d != idle_lvl)) begin
            first_edge_seen <= 1'b1;
            timer           <= 6'd0;
            presc_cnt       <= 5'd0;
          end
        end else if (edge_d) begin
          presc_cnt <= 5'd1;
          if (!pwm_mode) begin
            timer <= 6'd0;
            if (pulse_ge3 && cmp_lt) t_bit <= pulse_w;
            if (!(&bit_idx)) bit_idx <= bit_idx_inc;
          end else if (clean_d != idle_lvl) begin
            if ((|pulse_w[5:2]) && !(&pulse_w[5:4])) t_bit <= pulse_w;
            timer <= 6'd0;
          end else if (pulse_ge3) begin
            if (cmp_lt) t_split0 <= pulse_w;
            else        t_split1 <= pulse_w;
            if (!(&bit_idx)) bit_idx <= bit_idx_inc;
          end
        end else if (tick_en) begin
          if (&timer) begin
            if ((clean_d != idle_lvl) && (presc != 2'd3) && (bit_idx == 4'd0 || t_bit[5])) begin
              presc           <= presc + 2'd1;
              presc_cnt       <= 5'd0;
              timer           <= 6'd0;
              t_bit           <= 6'h3F;
              t_split0        <= 6'h3F;
              t_split1        <= 6'h00;
              bit_idx         <= 4'd0;
              first_edge_seen <= 1'b0;
            end
          end else begin
            timer <= timer_inc;
          end

          if (bit_idx[3] && (t_bit != 6'h3F) && (clean_d == idle_lvl) && at_eop) begin
            if (!pwm_mode && t_bit[5] && (presc != 2'd3)) begin
              presc           <= presc + 2'd1;
              presc_cnt       <= 5'd0;
              timer           <= 6'd0;
              t_bit           <= 6'h3F;
              bit_idx         <= 4'd0;
              first_edge_seen <= 1'b0;
            end else begin
              if (!pwm_mode) begin
                t_split0 <= t_half;
                t_split1 <= 6'd0;
              end
              in_frame <= 1'b0;
              timer    <= 6'd0;
              bit_idx  <= 4'd0;
              mode     <= MODE_LEARN_CAP;
            end
          end
        end
      end else if (is_rx_group) begin
        if (is_cap_mode && (learn_type == LTYPE_NRZ_RESP) && !resp_captured &&
            edge_a && !in_frame && (frames_left != 2'd0)) begin
          t_split1      <= timer;
          resp_captured <= 1'b1;
        end

        if (!in_frame) begin
          if (sof_ev) begin
            in_frame  <= 1'b1;
            timer     <= 6'd0;
            presc_cnt <= 5'd0;
            bit_idx   <= sync_mode ? 4'd1 : 4'd0;
            if (!is_cap_mode) begin
              rx_valid_flag <= 1'b0;
              err_flag      <= 1'b0;
              err_cnt       <= sync_mode && stat_err_now;
              pay_sr        <= sync_mode ? next_pay_sr : 8'h00;
            end
          end else if (is_cap_mode && tick_en) begin
            timer <= timer_inc;
          end
        end else if (sample_ev) begin
          if (sync_mode || pwm_mode) begin
            timer     <= 6'd0;
            presc_cnt <= 5'd0;
          end else begin
            timer <= timer_inc;
          end

          if (is_cap_mode && sync_mode && (bit_idx == 4'd1) && pulse_ge3) begin
            t_bit    <= pulse_w;
            t_split0 <= {1'b0, pulse_w[5:1]};
          end

          if (!is_cap_mode) begin
            err_cnt <= next_err_cnt;
            pay_sr  <= next_pay_sr;
          end

          if (at_frame_end) begin
            in_frame <= 1'b0;
            bit_idx  <= 4'd0;
            timer    <= 6'd0;
            if (is_cap_mode) begin
              frames_left <= frames_left - 2'd1;
              if (frames_left == 2'd1) begin
                learn_done <= 1'b1;
                mode       <= MODE_IDLE;
              end
            end else if (frame_ok) begin
              rx_out_lat    <= next_pay_sr;
              rx_valid_flag <= 1'b1;
              if (mode == MODE_AUTO_RX) begin
                if (tx_shadow_valid) begin
                  pay_sr          <= tx_shadow;
                  tx_shadow_valid <= 1'b0;
                end
                if (t_split1 == 6'd0) begin
                  in_frame <= 1'b1;
                  mode     <= MODE_AUTO_TX;
                end else begin
                  mode <= MODE_AUTO_WAIT;
                end
              end
            end else begin
              err_flag <= 1'b1;
            end
          end else begin
            bit_idx <= bit_idx_inc;
          end
        end else if (!sync_mode && edge_d && (is_cap_mode || pwm_mode || auto_resync)) begin
          timer     <= 6'd0;
          presc_cnt <= 5'd0;
        end else if (tick_en) begin
          if (!pwm_mode && !sync_mode && timer_done)
            timer <= 6'd0;
          else
            timer <= timer_inc;
        end
      end else if (mode == MODE_AUTO_WAIT) begin
        if (tick_en) begin
          if (timer_done) begin
            timer    <= 6'd0;
            in_frame <= 1'b1;
            bit_idx  <= 4'd0;
            mode     <= MODE_AUTO_TX;
          end else begin
            timer <= timer_inc;
          end
        end
      end else if (is_tx_state) begin
        if (!in_frame) begin
          if (tx_shadow_valid) begin
            pay_sr          <= tx_shadow;
            tx_shadow_valid <= 1'b0;
            in_frame        <= 1'b1;
            bit_idx         <= 4'd0;
            timer           <= 6'd0;
            presc_cnt       <= 5'd0;
          end
        end else if (tick_en) begin
          if (timer_done) begin
            timer <= 6'd0;
            if (!cur_is_stat) pay_sr <= {1'b0, pay_sr[7:1]};
            if (at_frame_end) begin
              bit_idx <= 4'd0;
              if (mode == MODE_AUTO_TX) begin
                in_frame <= 1'b0;
                sync_d0  <= idle_lvl;
                sync_d1  <= idle_lvl;
                deg_d    <= {2{idle_lvl}};
                clean_d  <= idle_lvl;
                prev_d   <= idle_lvl;
                mode     <= MODE_AUTO_RX;
              end else if (tx_shadow_valid) begin
                pay_sr          <= tx_shadow;
                tx_shadow_valid <= 1'b0;
              end else begin
                in_frame <= 1'b0;
              end
            end else begin
              bit_idx <= bit_idx_inc;
            end
          end else begin
            timer <= timer_inc;
          end
        end
      end
    end
  end

  reg [7:0] dout_mux;
  always @(*) begin
    case (reg_sel)
      2'd0: dout_mux = rx_out_lat;
      2'd1: dout_mux = {presc, target_len, pwm_mode, sync_mode};
      2'd2: dout_mux = {2'b00, t_bit};
      2'd3: dout_mux = static_mask_lo;
    endcase
  end
  assign uo_out = dout_mux;

  wire drive_data_en = is_tx_state && (in_frame || (mode == MODE_TX_MIMIC));
  wire wire_data_out = open_drain ? 1'b0 : tx_line_val;
  wire wire_data_oe  = drive_data_en ? (open_drain ? ~tx_line_val : 1'b1) : 1'b0;
  wire wire_aux_oe   = is_tx_state && drive_aux_clk;
  wire wire_aux_out  = wire_aux_oe ? aux_clk_val : 1'b0;

  assign uio_out = {tx_ready, err_flag, rx_valid_flag, learn_done, 2'b00, wire_aux_out, wire_data_out};
  assign uio_oe  = {4'b1111, 2'b00, wire_aux_oe, wire_data_oe};

  wire _unused = &{ena, uio_in[7:4], 1'b0};

endmodule
