`timescale 1ns / 1ps

module recovery_unit (
    input  wire         clk,
    input  wire         rst,
    // Verified Commit Stream from Lockstep Checker
    input  wire         verified_valid,
    input  wire [31:0]  verified_pc,
    input  wire         verified_we,
    input  wire [4:0]   verified_rd,
    input  wire [31:0]  verified_wdata,
    // Fault Trigger from Lockstep Checker
    input  wire         mismatch_detected,
    // Recovery & Stagger Control Outputs
    output reg          m_flush_recover,
    output reg          c_flush_recover,
    output reg  [31:0]  recover_pc,
    output reg          restore_en,
    output wire [991:0] shadow_rf_bus,
    output wire         clear_checker_hist,
    // Telemetry & Fail-Safe Status
    output reg          failsafe_lock,
    output reg  [7:0]   recovery_count
);

    localparam [1:0] ST_NORMAL       = 2'b00;
    localparam [1:0] ST_RESTORE_C1   = 2'b01; // Cycle 1: Parallel-load shadow RF & PC
    localparam [1:0] ST_STAGGER_C2   = 2'b10; // Cycle 2: Master fetches, Checker holds 1-cycle stagger
    localparam [1:0] ST_FAILSAFE     = 2'b11; // Permanent fault latched -> emergency braking

    reg [1:0]  state;
    reg [31:0] shadow_regs [1:31];
    reg [31:0] last_verified_pc;
    reg [31:0] last_fault_pc;
    reg        retry_pending;

    integer i;
    genvar g;
    generate
        for (g = 1; g < 32; g = g + 1) begin : gen_shadow_bus
            assign shadow_rf_bus[(g-1)*32 +: 32] = shadow_regs[g];
        end
    endgenerate

    assign clear_checker_hist = (state != ST_NORMAL);

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            state            <= ST_STAGGER_C2; // Boot with 1-cycle stagger between Master & Checker
            last_verified_pc <= 32'h0000_0000;
            last_fault_pc    <= 32'hFFFF_FFFF;
            retry_pending    <= 1'b0;
            failsafe_lock    <= 1'b0;
            recovery_count   <= 8'd0;
            for (i = 1; i < 32; i = i + 1)
                shadow_regs[i] <= 32'b0;
        end else begin
            case (state)
                ST_NORMAL: begin
                    if (mismatch_detected) begin
                        // Check if this exact PC already failed on an immediate retry -> permanent fault
                        if (retry_pending && ((last_verified_pc + 32'd4) == last_fault_pc)) begin
                            state         <= ST_FAILSAFE;
                            failsafe_lock <= 1'b1;
                        end else begin
                            state          <= ST_RESTORE_C1;
                            last_fault_pc  <= last_verified_pc + 32'd4;
                            retry_pending  <= 1'b1;
                            recovery_count <= recovery_count + 8'd1;
                        end
                    end else if (verified_valid) begin
                        last_verified_pc <= verified_pc;
                        retry_pending    <= 1'b0; // Instruction retired cleanly -> clear retry flag
                        if (verified_we && (verified_rd != 5'd0))
                            shadow_regs[verified_rd] <= verified_wdata;
                    end
                end

                // Rollback Cycle 1: Flush both cores, restore shadow RF & golden restart PC
                ST_RESTORE_C1: begin
                    state <= ST_STAGGER_C2;
                end

                // Rollback Cycle 2: Master starts fetching at recover_pc; Checker stays flushed 1 cycle
                ST_STAGGER_C2: begin
                    state <= ST_NORMAL; // Rollback Cycle 3: Checker releases -> staggered lockstep active
                end

                ST_FAILSAFE: begin
                    failsafe_lock <= 1'b1;
                end
            endcase
        end
    end

    // Combinational control outputs for deterministic 3-cycle rollback
    always @(*) begin
        m_flush_recover = 1'b0;
        c_flush_recover = 1'b0;
        restore_en      = 1'b0;
        recover_pc      = (last_verified_pc == 32'b0 && recovery_count == 8'd0) ? 32'b0 : (last_verified_pc + 32'd4);

        case (state)
            ST_NORMAL: begin
                if (mismatch_detected) begin
                    m_flush_recover = 1'b1;
                    c_flush_recover = 1'b1;
                end
            end

            ST_RESTORE_C1: begin
                m_flush_recover = 1'b1;
                c_flush_recover = 1'b1;
                restore_en      = 1'b1;
            end

            ST_STAGGER_C2: begin
                m_flush_recover = 1'b0; // Master advances on cycle 2
                c_flush_recover = 1'b1; // Checker stays 1 cycle behind Master
                restore_en      = 1'b0;
            end

            ST_FAILSAFE: begin
                m_flush_recover = 1'b1;
                c_flush_recover = 1'b1;
                restore_en      = 1'b0;
            end
        endcase
    end

endmodule