`timescale 1ns / 1ps

module bbw_voter_unit (
    input  wire [31:0] operand_a,   // {ch_b[15:0], ch_a[15:0]}
    input  wire [31:0] operand_b,   // {prev_cmd[15:0], thresh[15:0]}
    input  wire        mode_plaus,  // 0: Dual-Sensor Plausibility Check, 1: Plausibility + Slew Check
    output reg  [31:0] voter_result // {crit_fault, fault_code[1:0], 13'd0, brake_cmd[15:0]}
);

    localparam [15:0] ADC_MAX_VALID = 16'h0FFF; // 12-bit ADC upper bound (0..4095)

    wire [15:0] ch_a     = operand_a[15:0];
    wire [15:0] ch_b     = operand_a[31:16];
    wire [15:0] thresh   = operand_b[15:0];
    wire [15:0] prev_cmd = operand_b[31:16];

    // 1. Individual sensor range bounds (detects open-circuit / Vcc short)
    wire valid_a = (ch_a <= ADC_MAX_VALID);
    wire valid_b = (ch_b <= ADC_MAX_VALID);

    // 2. Dual-channel cross-plausibility difference |ch_a - ch_b|
    wire [15:0] diff_ab  = (ch_a >= ch_b) ? (ch_a - ch_b) : (ch_b - ch_a);
    wire        plaus_ok = (diff_ab <= thresh);

    // 3. Dual-sensor average command
    wire [16:0] sum_ab = {1'b0, ch_a} + {1'b0, ch_b};
    wire [15:0] avg_ab = sum_ab[16:1];

    // 4. Optional slew-rate check against previous valid command (uses thresh as max_slew)
    wire [15:0] slew_diff = (avg_ab >= prev_cmd) ? (avg_ab - prev_cmd) : (prev_cmd - avg_ab);
    wire        slew_ok   = (slew_diff <= thresh);

    always @(*) begin
        if (!valid_a && !valid_b) begin
            // Both sensors out of range -> fail-safe full braking, fault_code = 2'b11
            voter_result = {1'b1, 2'b11, 13'd0, ADC_MAX_VALID};
        end else if (!valid_a) begin
            // Sensor A out of range -> fail-safe full braking, fault_code = 2'b01
            voter_result = {1'b1, 2'b01, 13'd0, ADC_MAX_VALID};
        end else if (!valid_b) begin
            // Sensor B out of range -> fail-safe full braking, fault_code = 2'b10
            voter_result = {1'b1, 2'b10, 13'd0, ADC_MAX_VALID};
        end else if (mode_plaus ? !slew_ok : !plaus_ok) begin
            // Cross-channel discrepancy (or slew violation) -> fail-safe full braking, fault_code = 2'b11
            voter_result = {1'b1, 2'b11, 13'd0, ADC_MAX_VALID};
        end else begin
            // Both sensors healthy and plausible -> output averaged brake demand
            voter_result = {1'b0, 2'b00, 13'd0, avg_ab};
        end
    end

endmodule