// ============================================================================
// hil_plant.v - real-time averaged plant for FPGA hardware-in-the-loop
//
// PV array + boost, battery buck-boost (Thevenin battery), UC buck-boost,
// 300 V DC bus, averaged two-level inverter and surface PMSM (dq frame).
// Same equations as sim/hess.py and ctrl/plant_ref.c (forward Euler).
//
// One pulse on `step` advances the plant by dt (P_dt, 5 us by default).
// A step takes 7 clock cycles, so at 100 MHz the plant could run at well
// under 1 us; 5 us matches the paper's fixed-step solver.
//
// Formats: states Q16.32 (48-bit signed), datapath Q16.16 (32-bit signed),
//          duties Q0.16 (16-bit unsigned), theta Q0.32 turns (unsigned).
// Derived outputs (Vb_t, Vuc_t, ia, ib, ic, Te) are computed inside the step
// pipeline and therefore lag the state outputs by one step.
// ============================================================================
`default_nettype none

module hil_plant (
    input  wire               clk,
    input  wire               rst,
    input  wire               step,      // 1-cycle pulse: advance dt
    output reg                busy,
    // controller -> plant
    input  wire        [15:0] duty_pv,   // boost duty
    input  wire        [15:0] duty_bat,  // battery converter duty
    input  wire        [15:0] duty_uc,   // UC converter duty
    input  wire               uc_en,     // UC converter gate enable
    input  wire        [15:0] duty_a,    // inverter leg duties
    input  wire        [15:0] duty_b,
    input  wire        [15:0] duty_c,
    // environment
    input  wire signed [31:0] irr_g,     // irradiance, W/m^2 (Q16.16)
    input  wire signed [31:0] load_tl,   // load torque, N.m (Q16.16)
    // plant -> controller ("sensors"), Q16.16
    output wire signed [31:0] m_vbus,
    output wire signed [31:0] m_vpv,
    output wire signed [31:0] m_ipv,
    output wire signed [31:0] m_ib,
    output wire signed [31:0] m_iuc,
    output wire signed [31:0] m_w,
    output wire        [31:0] m_theta,   // electrical angle, Q0.32 turns
    output reg  signed [31:0] m_vbt,
    output reg  signed [31:0] m_vuct,
    output reg  signed [31:0] m_ia,
    output reg  signed [31:0] m_ib_ph,
    output reg  signed [31:0] m_ic,
    output reg  signed [31:0] m_te
);

`include "gen/plant_coeffs.vh"

    // ---------------------------------------------------------------- helpers
    function automatic signed [31:0] mul;           // Q16.16 x Q16.16
        input signed [31:0] a, b;
        reg signed [63:0] p;
        begin
            p = a * b;
            mul = (p + 64'sd32768) >>> 16;
        end
    endfunction

    function automatic signed [63:0] mulc;          // x * C >>> S (rounded)
        input signed [31:0] a, c;
        input integer s;
        reg signed [63:0] p;
        begin
            p = a * c;
            mulc = (p + (64'sd1 <<< (s - 1))) >>> s;
        end
    endfunction

    // ------------------------------------------------------------------ ROMs
    reg signed [31:0] pv_rom  [0:1024];
    reg signed [31:0] sin_rom [0:1024];
    initial begin
        $readmemh("gen/pv_lut.hex",  pv_rom);
        $readmemh("gen/sin_lut.hex", sin_rom);
    end

    // ---------------------------------------------------------------- states
    reg signed [47:0] s_vbus, s_vpv, s_ipv, s_ib, s_v1b, s_qb, s_iuc, s_vuc, s_id, s_iq, s_w;
    reg        [31:0] s_th;

    // Q16.16 views
    wire signed [31:0] vbus = s_vbus[47:16], vpv = s_vpv[47:16], ipv = s_ipv[47:16];
    wire signed [31:0] ib = s_ib[47:16], v1b = s_v1b[47:16], qb = s_qb[47:16];
    wire signed [31:0] iuc = s_iuc[47:16], vuc = s_vuc[47:16];
    wire signed [31:0] id = s_id[47:16], iq = s_iq[47:16], w = s_w[47:16];

    assign m_vbus = vbus; assign m_vpv = vpv; assign m_ipv = ipv; assign m_ib = ib;
    assign m_iuc = iuc; assign m_w = w; assign m_theta = s_th;

    wire signed [31:0] dpv = {16'd0, duty_pv}, dbt = {16'd0, duty_bat}, duc = {16'd0, duty_uc};
    wire signed [31:0] da = {16'd0, duty_a}, db = {16'd0, duty_b}, dc = {16'd0, duty_c};

    // ------------------------------------------------------- pipeline regs
    reg [2:0] st;
    // stage 1
    reg signed [31:0] p_omd_vbus, p_db_vbus, p_duc_vbus, p_rpv_ipv, p_rb_ib, p_r0b_ib;
    reg signed [31:0] p_ocv, p_ruct_iuc, p_resr_iuc, p_rs_id, p_rs_iq, p_we, p_bf_w, p_te;
    reg signed [31:0] p_v1_r1, p_vbus_rl, p_omd_ipv, p_db_ib, p_duc_iuc, p_kg_g;
    reg signed [31:0] p_dal_vbus, p_dbe_vbus;
    reg        [9:0]  a_pv, a_s0, a_c0, a_s1, a_c1;
    reg        [15:0] f_pv, f_s0, f_c0, f_s1, f_c1;
    // stage 2
    reg signed [31:0] q_pvf, q_s0, q_c0, q_s1, q_c1, q_al, q_be, q_wels, q_welam, q_teff;
    // stage 3
    reg signed [31:0] r_vd, r_vq, r_ia, r_ib, r_wl_iq, r_wl_id, r_ipvsrc;
    // stage 4
    reg signed [31:0] n_ipv, n_vpv, n_ib, n_v1, n_iuc, n_id, n_iq, n_w, n_iinv, n_vbt;
    // stage 5
    reg signed [31:0] n_ibus;
    reg signed [47:0] d_ipv, d_vpv, d_ib, d_v1, d_qb, d_iuc, d_vuc, d_id, d_iq, d_w;
    reg        [31:0] d_th;

    // interpolated ROM read: y = rom[a] + (rom[a+1]-rom[a]) * f / 2^16
    function automatic signed [31:0] interp;
        input signed [31:0] y0, y1;
        input [15:0] f;
        reg signed [63:0] p;
        begin
            p = (y1 - y0) * $signed({16'd0, f});
            interp = y0 + ((p + 64'sd32768) >>> 16);
        end
    endfunction

    wire signed [31:0] vpv_c = (vpv < 0) ? 32'sd0 : ((vpv > PV_VMAX) ? PV_VMAX : vpv);
    wire [31:0] th_c  = s_th + 32'h4000_0000;            // +1/4 turn  -> cos
    wire [31:0] th1   = s_th - 32'h5555_5555;            // -1/3 turn  -> phase b
    wire [31:0] th1_c = th1 + 32'h4000_0000;

    always @(posedge clk) begin
        if (rst) begin
            st <= 3'd0; busy <= 1'b0;
            s_vbus <= INIT_VBUS; s_vpv <= INIT_VPV; s_ipv <= INIT_IPV; s_ib <= INIT_IB;
            s_v1b <= INIT_V1B; s_qb <= INIT_QB; s_iuc <= INIT_IUC; s_vuc <= INIT_VUC;
            s_id <= INIT_ID; s_iq <= INIT_IQ; s_w <= INIT_W; s_th <= 32'd0;
            m_vbt <= INIT_VBT[47:16]; m_vuct <= INIT_VUCT[47:16];
            m_ia <= 0; m_ib_ph <= 0; m_ic <= 0; m_te <= 0;
        end else begin
            case (st)
            3'd0: if (step) begin st <= 3'd1; busy <= 1'b1; end
            // ---- stage 1: products of states and inputs, ROM addresses
            3'd1: begin
                p_omd_vbus <= mul(32'sd65536 - dpv, vbus);
                p_db_vbus  <= mul(dbt, vbus);
                p_duc_vbus <= mul(duc, vbus);
                p_rpv_ipv  <= mulc(ipv, RPV_C, RPV_S);
                p_rb_ib    <= mulc(ib, RB_C, RB_S);
                p_r0b_ib   <= mulc(ib, R0B_C, R0B_S);
                p_ocv      <= VB0 + mulc(qb, KOCV_C, KOCV_S);
                p_ruct_iuc <= mulc(iuc, RUCT_C, RUCT_S);
                p_resr_iuc <= mulc(iuc, RESR_C, RESR_S);
                p_rs_id    <= mulc(id, RS_C, RS_S);
                p_rs_iq    <= mulc(iq, RS_C, RS_S);
                p_we       <= mulc(w, PP_C, PP_S);
                p_bf_w     <= mulc(w, BF_C, BF_S);
                p_te       <= mulc(iq, KT_C, KT_S);
                p_v1_r1    <= mulc(v1b, INVR1_C, INVR1_S);
                p_vbus_rl  <= mulc(vbus, INVRL_C, INVRL_S);
                p_omd_ipv  <= mul(32'sd65536 - dpv, ipv);
                p_db_ib    <= mul(dbt, ib);
                p_duc_iuc  <= mul(duc, iuc);
                p_kg_g     <= mulc(irr_g, KG_C, KG_S);
                p_dal_vbus <= mul((da <<< 1) - db - dc, vbus);
                p_dbe_vbus <= mul(db - dc, vbus);
                a_pv <= vpv_c[23:14]; f_pv <= {vpv_c[13:0], 2'b00};   // 0.25 V / entry
                a_s0 <= s_th[31:22];  f_s0 <= s_th[21:6];
                a_c0 <= th_c[31:22];  f_c0 <= th_c[21:6];
                a_s1 <= th1[31:22];   f_s1 <= th1[21:6];
                a_c1 <= th1_c[31:22]; f_c1 <= th1_c[21:6];
                st <= 3'd2;
            end
            // ---- stage 2: LUT interpolation, frame voltages, speed products
            3'd2: begin
                q_pvf  <= interp(pv_rom[a_pv], pv_rom[a_pv + 11'd1], f_pv);
                q_s0   <= interp(sin_rom[a_s0], sin_rom[a_s0 + 11'd1], f_s0);
                q_c0   <= interp(sin_rom[a_c0], sin_rom[a_c0 + 11'd1], f_c0);
                q_s1   <= interp(sin_rom[a_s1], sin_rom[a_s1 + 11'd1], f_s1);
                q_c1   <= interp(sin_rom[a_c1], sin_rom[a_c1 + 11'd1], f_c1);
                q_al   <= mulc(p_dal_vbus, THIRD_C, THIRD_S);
                q_be   <= mulc(p_dbe_vbus, INVSQ3_C, INVSQ3_S);
                q_wels <= mulc(p_we, LS_C, LS_S);
                q_welam <= mulc(p_we, LAM_C, LAM_S);
                q_teff <= (w >= 32'sd65536) ? load_tl : mul(load_tl, w);
                st <= 3'd3;
            end
            // ---- stage 3: Park transform, phase currents, PV source current
            3'd3: begin
                r_vd <= mul(q_al, q_c0) + mul(q_be, q_s0);
                r_vq <= mul(q_be, q_c0) - mul(q_al, q_s0);
                r_ia <= mul(id, q_c0) - mul(iq, q_s0);
                r_ib <= mul(id, q_c1) - mul(iq, q_s1);
                r_wl_iq <= mul(q_wels, iq);
                r_wl_id <= mul(q_wels, id);
                r_ipvsrc <= (p_kg_g > q_pvf) ? (p_kg_g - q_pvf) : 32'sd0;
                st <= 3'd4;
            end
            // ---- stage 4: derivative numerators, inverter DC current
            3'd4: begin
                n_iinv <= mul(da, r_ia) + mul(db, r_ib) + mul(dc, -r_ia - r_ib);
                n_ipv  <= vpv - p_rpv_ipv - p_omd_vbus;
                n_vpv  <= r_ipvsrc - ipv;
                n_vbt  <= p_ocv - v1b - p_r0b_ib;
                n_ib   <= p_ocv - v1b - p_r0b_ib - p_rb_ib - p_db_vbus;
                n_v1   <= ib - p_v1_r1;
                n_iuc  <= vuc - p_ruct_iuc - p_duc_vbus;
                n_id   <= r_vd - p_rs_id + r_wl_iq;
                n_iq   <= r_vq - p_rs_iq - r_wl_id - q_welam;
                n_w    <= p_te - q_teff - p_bf_w;
                // derived sensor outputs (state at start of this step)
                m_ia <= r_ia; m_ib_ph <= r_ib; m_ic <= -r_ia - r_ib; m_te <= p_te;
                m_vuct <= vuc - p_resr_iuc;
                st <= 3'd5;
            end
            // ---- stage 5: state increments (coef = c * dt)
            3'd5: begin
                m_vbt  <= n_vbt;
                n_ibus <= p_omd_ipv + p_db_ib + (uc_en ? p_duc_iuc : 32'sd0) - n_iinv - p_vbus_rl;
                d_ipv <= mulc(n_ipv, DT_LPV_C, DT_LPV_S);
                d_vpv <= mulc(n_vpv, DT_CPV_C, DT_CPV_S);
                d_ib  <= mulc(n_ib,  DT_LB_C,  DT_LB_S);
                d_v1  <= mulc(n_v1,  DT_C1B_C, DT_C1B_S);
                d_qb  <= mulc(ib,    DT_QB_C,  DT_QB_S);
                d_iuc <= mulc(n_iuc, DT_LUC_C, DT_LUC_S);
                d_vuc <= mulc(iuc,   DT_CUC_C, DT_CUC_S);
                d_id  <= mulc(n_id,  DT_LS_C,  DT_LS_S);
                d_iq  <= mulc(n_iq,  DT_LS_C,  DT_LS_S);
                d_w   <= mulc(n_w,   DT_J_C,   DT_J_S);
                d_th  <= mulc(w,     DT_TH_C,  DT_TH_S);
                st <= 3'd6;
            end
            // ---- stage 6: integrate
            3'd6: begin
                s_ipv  <= (s_ipv + d_ipv < 0) ? 48'sd0 : s_ipv + d_ipv;   // boost diode
                s_vpv  <= s_vpv + d_vpv;
                s_ib   <= s_ib + d_ib;
                s_v1b  <= s_v1b + d_v1;
                s_qb   <= s_qb - d_qb;
                s_iuc  <= uc_en ? s_iuc + d_iuc : 48'sd0;
                s_vuc  <= s_vuc - d_vuc;
                s_id   <= s_id + d_id;
                s_iq   <= s_iq + d_iq;
                s_w    <= s_w + d_w;
                s_th   <= s_th + d_th;
                s_vbus <= s_vbus + mulc(n_ibus, DT_CBUS_C, DT_CBUS_S);
                st <= 3'd0; busy <= 1'b0;
            end
            default: st <= 3'd0;
            endcase
        end
    end
endmodule

`default_nettype wire
