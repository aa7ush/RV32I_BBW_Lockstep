`timescale 1ns / 1ps

module tb_vote_isa;
    reg clk, rst;
    wire [31:0] imem_addr, dmem_addr, dmem_wdata;
    wire dmem_mem_read, dmem_mem_write;
    wire [2:0] dmem_funct3;
    wire [31:0] debug_pc, debug_instr, debug_alu_res, wb_commit_wdata;
    wire wb_commit_we;
    wire [4:0] wb_commit_rd;

    reg [31:0] imem [0:63];
    wire [31:0] imem_rdata = imem[imem_addr[7:2]];

    riscv_pipelined_top dut (
        .clk(clk), .rst(rst),
        .imem_addr(imem_addr), .imem_rdata(imem_rdata),
        .dmem_mem_read(dmem_mem_read), .dmem_mem_write(dmem_mem_write),
        .dmem_funct3(dmem_funct3), .dmem_addr(dmem_addr),
        .dmem_wdata(dmem_wdata), .dmem_rdata(32'b0),
        .debug_pc(debug_pc), .debug_instr(debug_instr), .debug_alu_res(debug_alu_res),
        .wb_commit_we(wb_commit_we), .wb_commit_rd(wb_commit_rd), .wb_commit_wdata(wb_commit_wdata)
    );

    always #5 clk = ~clk;

    function [31:0] enc_plaus2(input [4:0] rd, input [4:0] rs1, input [4:0] rs2);
        enc_plaus2 = {7'b0000001, rs2, rs1, 3'b000, rd, 7'b0001011};
    endfunction

    integer i;
    initial begin
        clk = 0; rst = 1;
        for (i = 0; i < 64; i = i + 1) imem[i] = 32'h0000_0013; // NOP

        // Case 1: Both healthy (ChA=1200, ChB=1208, Thresh=25) -> expect 1204, crit=0, fault=00
        // Case 2: Ch A out-of-range (ChA=4096, ChB=1200, Thresh=25) -> expect 0x0FFF, crit=1, fault=01
        // Case 3: Ch B out-of-range (ChA=1200, ChB=5000, Thresh=25) -> expect 0x0FFF, crit=1, fault=10
        // Case 4: Discrepancy > Thresh (ChA=1000, ChB=1350, Thresh=25) -> expect 0x0FFF, crit=1, fault=11
        imem[0] = enc_plaus2(5'd10, 5'd1, 5'd2);
        imem[1] = enc_plaus2(5'd11, 5'd3, 5'd4);
        imem[2] = enc_plaus2(5'd12, 5'd5, 5'd6);
        imem[3] = enc_plaus2(5'd13, 5'd7, 5'd8);

        #12;
        dut.u_regfile.regs[1] = {16'd1208, 16'd1200};
        dut.u_regfile.regs[2] = {16'd0,    16'd25};

        dut.u_regfile.regs[3] = {16'd1200, 16'd4096};
        dut.u_regfile.regs[4] = {16'd0,    16'd25};

        dut.u_regfile.regs[5] = {16'd5000, 16'd1200};
        dut.u_regfile.regs[6] = {16'd0,    16'd25};

        dut.u_regfile.regs[7] = {16'd1350, 16'd1000};
        dut.u_regfile.regs[8] = {16'd0,    16'd25};

        rst = 0;
        #120;

        $display("=== STEP 2 DUAL-SENSOR PLAUSIBILITY ISA VERIFICATION ===");
        $display("x10 (Both Healthy) : cmd=%0d, fault=%b, crit=%b", dut.u_regfile.regs[10][15:0], dut.u_regfile.regs[10][30:29], dut.u_regfile.regs[10][31]);
        $display("x11 (Ch A OOR)     : cmd=0x%03h, fault=%b, crit=%b", dut.u_regfile.regs[11][15:0], dut.u_regfile.regs[11][30:29], dut.u_regfile.regs[11][31]);
        $display("x12 (Ch B OOR)     : cmd=0x%03h, fault=%b, crit=%b", dut.u_regfile.regs[12][15:0], dut.u_regfile.regs[12][30:29], dut.u_regfile.regs[12][31]);
        $display("x13 (Mismatch)     : cmd=0x%03h, fault=%b, crit=%b", dut.u_regfile.regs[13][15:0], dut.u_regfile.regs[13][30:29], dut.u_regfile.regs[13][31]);

        if (dut.u_regfile.regs[10] === {1'b0, 2'b00, 13'd0, 16'd1204} &&
            dut.u_regfile.regs[11] === {1'b1, 2'b01, 13'd0, 16'h0FFF} &&
            dut.u_regfile.regs[12] === {1'b1, 2'b10, 13'd0, 16'h0FFF} &&
            dut.u_regfile.regs[13] === {1'b1, 2'b11, 13'd0, 16'h0FFF})
            $display("PASS: All 4 dual-sensor BBW plausibility cases verified in 1 cycle/instr!");
        else
            $display("FAIL: Mismatch in dual-sensor plausibility output!");

        $finish;
    end
endmodule