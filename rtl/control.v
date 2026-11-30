`timescale 1ns / 1ps

module control (
    input  wire [6:0] opcode,
    output reg        reg_write,
    output reg        alu_src_a, // 0: rs1, 1: PC (for AUIPC)
    output reg        alu_src_b, // 0: rs2, 1: imm
    output reg        mem_read,
    output reg        mem_write,
    output reg  [1:0] wb_sel,    // 00: ALU result, 01: Mem data, 10: PC + 4, 11: Imm (LUI)
    output reg        branch,
    output reg        jump,      // JAL
    output reg        jalr,      // JALR
    output reg  [2:0] alu_op
);

    // RV32I Base Opcodes
    localparam OP_R_TYPE  = 7'b0110011;
    localparam OP_I_ALU   = 7'b0010011;
    localparam OP_LOAD    = 7'b0000011;
    localparam OP_STORE   = 7'b0100011;
    localparam OP_BRANCH  = 7'b1100011;
    localparam OP_LUI     = 7'b0110111;
    localparam OP_AUIPC   = 7'b0010111;
    localparam OP_JAL     = 7'b1101111;
    localparam OP_JALR    = 7'b1100111;
    // Custom ISA Extension (RISC-V custom-0 space)
    localparam OP_CUSTOM0 = 7'b0001011; // Hardware BBW Voter / Plausibility

    always @(*) begin
        reg_write = 1'b0;
        alu_src_a = 1'b0;
        alu_src_b = 1'b0;
        mem_read  = 1'b0;
        mem_write = 1'b0;
        wb_sel    = 2'b00;
        branch    = 1'b0;
        jump      = 1'b0;
        jalr      = 1'b0;
        alu_op    = 3'b000;

        case (opcode)
            OP_R_TYPE: begin
                reg_write = 1'b1;
                alu_src_b = 1'b0;
                wb_sel    = 2'b00;
                alu_op    = 3'b010;
            end

            OP_I_ALU: begin
                reg_write = 1'b1;
                alu_src_b = 1'b1;
                wb_sel    = 2'b00;
                alu_op    = 3'b011;
            end

            OP_LOAD: begin
                reg_write = 1'b1;
                alu_src_b = 1'b1;
                mem_read  = 1'b1;
                wb_sel    = 2'b01;
                alu_op    = 3'b000;
            end

            OP_STORE: begin
                alu_src_b = 1'b1;
                mem_write = 1'b1;
                alu_op    = 3'b000;
            end

            OP_BRANCH: begin
                alu_src_b = 1'b0;
                branch    = 1'b1;
                alu_op    = 3'b001;
            end

            OP_LUI: begin
                reg_write = 1'b1;
                wb_sel    = 2'b11;
            end

            OP_AUIPC: begin
                reg_write = 1'b1;
                alu_src_a = 1'b1;
                alu_src_b = 1'b1;
                wb_sel    = 2'b00;
                alu_op    = 3'b000;
            end

            OP_JAL: begin
                reg_write = 1'b1;
                wb_sel    = 2'b10;
                jump      = 1'b1;
            end

            OP_JALR: begin
                reg_write = 1'b1;
                alu_src_b = 1'b1;
                wb_sel    = 2'b10;
                jalr      = 1'b1;
                alu_op    = 3'b000;
            end

            OP_CUSTOM0: begin
                reg_write = 1'b1;
                alu_src_a = 1'b0; // rs1
                alu_src_b = 1'b0; // rs2
                wb_sel    = 2'b00; // ALU / Voter result
                alu_op    = 3'b100; // Custom BBW Voter
            end

            default: begin
            end
        endcase
    end

endmodule