`timescale 1ns / 1ps

module regfile (
    input  wire         clk,
    input  wire         we,
    input  wire [4:0]   rs1,
    input  wire [4:0]   rs2,
    input  wire [4:0]   rd,
    input  wire [31:0]  wd,
    // Parallel Checkpoint Restore Interface (31 x 32-bit = 992 bits for x1..x31)
    input  wire         restore_en,
    input  wire [991:0] shadow_rf_bus,
    output wire [31:0]  rd1,
    output wire [31:0]  rd2
);

    reg [31:0] regs [31:0];
    integer i;

    initial begin
        for (i = 0; i < 32; i = i + 1)
            regs[i] = 32'b0;
    end

    // Same-cycle WB->ID bypass + hardwired x0
    assign rd1 = (rs1 == 5'd0)       ? 32'b0 :
                 (we && (rd == rs1)) ? wd    :
                                       regs[rs1];

    assign rd2 = (rs2 == 5'd0)       ? 32'b0 :
                 (we && (rd == rs2)) ? wd    :
                                       regs[rs2];

    always @(posedge clk) begin
        if (restore_en) begin
            regs[0] <= 32'b0;
            for (i = 1; i < 32; i = i + 1)
                regs[i] <= shadow_rf_bus[(i-1)*32 +: 32];
        end else if (we && (rd != 5'd0)) begin
            regs[rd] <= wd;
        end
    end

endmodule