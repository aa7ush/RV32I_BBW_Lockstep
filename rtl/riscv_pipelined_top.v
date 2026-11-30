`timescale 1ns / 1ps

module riscv_pipelined_top (
    input  wire         clk,
    input  wire         rst,
    // Rollback & Checkpoint Restore Controls
    input  wire         flush_recover,
    input  wire [31:0]  recover_pc,
    input  wire         restore_en,
    input  wire [991:0] shadow_rf_bus,
    // External Instruction Memory (IMEM) Interface
    output wire [31:0]  imem_addr,
    input  wire [31:0]  imem_rdata,
    // External Data Memory (DMEM) Interface
    output wire         dmem_mem_read,
    output wire         dmem_mem_write,
    output wire [2:0]   dmem_funct3,
    output wire [31:0]  dmem_addr,
    output wire [31:0]  dmem_wdata,
    input  wire [31:0]  dmem_rdata,
    // Debug / Lockstep Commit Observation Ports
    output wire [31:0]  debug_pc,
    output wire [31:0]  debug_instr,
    output wire [31:0]  debug_alu_res,
    output wire         wb_commit_valid,
    output wire [31:0]  wb_commit_pc,
    output wire         wb_commit_we,
    output wire [4:0]   wb_commit_rd,
    output wire [31:0]  wb_commit_wdata
);

    // =========================================================================
    // STAGE 1: INSTRUCTION FETCH (IF)
    // =========================================================================
    reg  [31:0] pc_curr;
    wire [31:0] pc_next, pc_plus4_if, instr_if;
    wire        stall_if, stall_id, flush_id, flush_ex;
    wire        pc_src_taken_ex;
    wire [31:0] branch_target_ex;

    assign pc_plus4_if = pc_curr + 32'd4;
    assign pc_next     = pc_src_taken_ex ? branch_target_ex : pc_plus4_if;
    assign imem_addr   = pc_curr;
    assign instr_if    = imem_rdata;
    assign debug_pc    = pc_curr;

    always @(posedge clk or posedge rst) begin
        if (rst)
            pc_curr <= 32'h0000_0000;
        else if (flush_recover)
            pc_curr <= recover_pc;
        else if (!stall_if)
            pc_curr <= pc_next;
    end

    // =========================================================================
    // IF / ID PIPELINE REGISTER
    // =========================================================================
    reg        if_id_valid;
    reg [31:0] if_id_pc, if_id_pc_plus4, if_id_instr;

    always @(posedge clk or posedge rst) begin
        if (rst || flush_recover || flush_id) begin
            if_id_valid    <= 1'b0;
            if_id_pc       <= 32'b0;
            if_id_pc_plus4 <= 32'b0;
            if_id_instr    <= 32'h0000_0013; // NOP
        end else if (!stall_id) begin
            if_id_valid    <= 1'b1;
            if_id_pc       <= pc_curr;
            if_id_pc_plus4 <= pc_plus4_if;
            if_id_instr    <= instr_if;
        end
    end

    assign debug_instr = if_id_instr;

    // =========================================================================
    // STAGE 2: INSTRUCTION DECODE (ID)
    // =========================================================================
    wire [6:0] opcode_id   = if_id_instr[6:0];
    wire [4:0] rd_id       = if_id_instr[11:7];
    wire [2:0] funct3_id   = if_id_instr[14:12];
    wire [4:0] rs1_id      = if_id_instr[19:15];
    wire [4:0] rs2_id      = if_id_instr[24:20];
    wire       funct7_5_id = if_id_instr[30];

    wire        reg_write_id, alu_src_a_id, alu_src_b_id, mem_read_id, mem_write_id;
    wire        branch_id, jump_id, jalr_id;
    wire [1:0]  wb_sel_id;
    wire [2:0]  alu_op_id;
    wire [31:0] rd1_id, rd2_id, imm_id;

    reg         mem_wb_reg_write;
    reg  [4:0]  mem_wb_rd;
    wire [31:0] wb_data;

    control u_control (
        .opcode(opcode_id), .reg_write(reg_write_id), .alu_src_a(alu_src_a_id),
        .alu_src_b(alu_src_b_id), .mem_read(mem_read_id), .mem_write(mem_write_id),
        .wb_sel(wb_sel_id), .branch(branch_id), .jump(jump_id), .jalr(jalr_id), .alu_op(alu_op_id)
    );

    regfile u_regfile (
        .clk(clk), .we(mem_wb_reg_write), .rs1(rs1_id), .rs2(rs2_id),
        .rd(mem_wb_rd), .wd(wb_data),
        .restore_en(restore_en), .shadow_rf_bus(shadow_rf_bus),
        .rd1(rd1_id), .rd2(rd2_id)
    );

    imm_gen u_imm_gen (
        .instr(if_id_instr), .imm_out(imm_id)
    );

    // =========================================================================
    // ID / EX PIPELINE REGISTER
    // =========================================================================
    reg         id_ex_valid;
    reg         id_ex_reg_write, id_ex_alu_src_a, id_ex_alu_src_b, id_ex_mem_read, id_ex_mem_write;
    reg         id_ex_branch, id_ex_jump, id_ex_jalr, id_ex_funct7_5;
    reg  [1:0]  id_ex_wb_sel;
    reg  [2:0]  id_ex_alu_op, id_ex_funct3;
    reg  [4:0]  id_ex_rs1, id_ex_rs2, id_ex_rd;
    reg  [31:0] id_ex_pc, id_ex_pc_plus4, id_ex_rd1, id_ex_rd2, id_ex_imm;

    always @(posedge clk or posedge rst) begin
        if (rst || flush_recover || flush_ex) begin
            id_ex_valid     <= 1'b0;
            id_ex_reg_write <= 1'b0;
            id_ex_alu_src_a <= 1'b0;
            id_ex_alu_src_b <= 1'b0;
            id_ex_mem_read  <= 1'b0;
            id_ex_mem_write <= 1'b0;
            id_ex_branch    <= 1'b0;
            id_ex_jump      <= 1'b0;
            id_ex_jalr      <= 1'b0;
            id_ex_funct7_5  <= 1'b0;
            id_ex_wb_sel    <= 2'b00;
            id_ex_alu_op    <= 3'b000;
            id_ex_funct3    <= 3'b000;
            id_ex_rs1       <= 5'd0;
            id_ex_rs2       <= 5'd0;
            id_ex_rd        <= 5'd0;
            id_ex_pc        <= 32'b0;
            id_ex_pc_plus4  <= 32'b0;
            id_ex_rd1       <= 32'b0;
            id_ex_rd2       <= 32'b0;
            id_ex_imm       <= 32'b0;
        end else begin
            id_ex_valid     <= if_id_valid;
            id_ex_reg_write <= reg_write_id;
            id_ex_alu_src_a <= alu_src_a_id;
            id_ex_alu_src_b <= alu_src_b_id;
            id_ex_mem_read  <= mem_read_id;
            id_ex_mem_write <= mem_write_id;
            id_ex_branch    <= branch_id;
            id_ex_jump      <= jump_id;
            id_ex_jalr      <= jalr_id;
            id_ex_funct7_5  <= funct7_5_id;
            id_ex_wb_sel    <= wb_sel_id;
            id_ex_alu_op    <= alu_op_id;
            id_ex_funct3    <= funct3_id;
            id_ex_rs1       <= rs1_id;
            id_ex_rs2       <= rs2_id;
            id_ex_rd        <= rd_id;
            id_ex_pc        <= if_id_pc;
            id_ex_pc_plus4  <= if_id_pc_plus4;
            id_ex_rd1       <= rd1_id;
            id_ex_rd2       <= rd2_id;
            id_ex_imm       <= imm_id;
        end
    end

    // =========================================================================
    // STAGE 3: EXECUTE (EX)
    // =========================================================================
    wire [1:0]  forward_a, forward_b;
    reg  [31:0] ex_mem_alu_res;
    reg  [4:0]  ex_mem_rd;
    reg         ex_mem_reg_write;

    forwarding_unit u_fwd (
        .id_ex_rs1(id_ex_rs1), .id_ex_rs2(id_ex_rs2),
        .ex_mem_rd(ex_mem_rd), .ex_mem_reg_write(ex_mem_reg_write),
        .mem_wb_rd(mem_wb_rd), .mem_wb_reg_write(mem_wb_reg_write),
        .forward_a(forward_a), .forward_b(forward_b)
    );

    wire [31:0] fwd_val_a = (forward_a == 2'b10) ? ex_mem_alu_res :
                            (forward_a == 2'b01) ? wb_data        :
                                                   id_ex_rd1;

    wire [31:0] fwd_val_b = (forward_b == 2'b10) ? ex_mem_alu_res :
                            (forward_b == 2'b01) ? wb_data        :
                                                   id_ex_rd2;

    wire [31:0] alu_in_a = id_ex_alu_src_a ? id_ex_pc  : fwd_val_a;
    wire [31:0] alu_in_b = id_ex_alu_src_b ? id_ex_imm : fwd_val_b;

    wire [3:0]  alu_ctrl_ex;
    wire [31:0] alu_res_ex;
    wire        alu_zero_ex, alu_lt_ex, alu_ltu_ex;

    alu_control u_alu_control (
        .alu_op(id_ex_alu_op), .funct3(id_ex_funct3),
        .funct7_5(id_ex_funct7_5), .alu_ctrl(alu_ctrl_ex)
    );

    alu u_alu (
        .a(alu_in_a), .b(alu_in_b), .alu_ctrl(alu_ctrl_ex),
        .result(alu_res_ex), .zero(alu_zero_ex), .lt(alu_lt_ex), .ltu(alu_ltu_ex)
    );

    assign debug_alu_res = alu_res_ex;

    reg take_branch_ex;
    always @(*) begin
        if (!id_ex_branch) begin
            take_branch_ex = 1'b0;
        end else begin
            case (id_ex_funct3)
                3'b000:  take_branch_ex = alu_zero_ex;
                3'b001:  take_branch_ex = ~alu_zero_ex;
                3'b100:  take_branch_ex = alu_lt_ex;
                3'b101:  take_branch_ex = ~alu_lt_ex;
                3'b110:  take_branch_ex = alu_ltu_ex;
                3'b111:  take_branch_ex = ~alu_ltu_ex;
                default: take_branch_ex = 1'b0;
            endcase
        end
    end

    assign pc_src_taken_ex  = id_ex_jump || id_ex_jalr || take_branch_ex;
    assign branch_target_ex = id_ex_jalr ? (alu_res_ex & ~32'd1) : (id_ex_pc + id_ex_imm);

    // =========================================================================
    // EX / MEM PIPELINE REGISTER
    // =========================================================================
    reg         ex_mem_valid, ex_mem_mem_read, ex_mem_mem_write;
    reg  [1:0]  ex_mem_wb_sel;
    reg  [2:0]  ex_mem_funct3;
    reg  [31:0] ex_mem_pc, ex_mem_write_data, ex_mem_pc_plus4, ex_mem_imm;

    always @(posedge clk or posedge rst) begin
        if (rst || flush_recover) begin
            ex_mem_valid      <= 1'b0;
            ex_mem_reg_write  <= 1'b0;
            ex_mem_mem_read   <= 1'b0;
            ex_mem_mem_write  <= 1'b0;
            ex_mem_wb_sel     <= 2'b00;
            ex_mem_funct3     <= 3'b000;
            ex_mem_rd         <= 5'd0;
            ex_mem_pc         <= 32'b0;
            ex_mem_alu_res    <= 32'b0;
            ex_mem_write_data <= 32'b0;
            ex_mem_pc_plus4   <= 32'b0;
            ex_mem_imm        <= 32'b0;
        end else begin
            ex_mem_valid      <= id_ex_valid;
            ex_mem_reg_write  <= id_ex_reg_write;
            ex_mem_mem_read   <= id_ex_mem_read;
            ex_mem_mem_write  <= id_ex_mem_write;
            ex_mem_wb_sel     <= id_ex_wb_sel;
            ex_mem_funct3     <= id_ex_funct3;
            ex_mem_rd         <= id_ex_rd;
            ex_mem_pc         <= id_ex_pc;
            ex_mem_alu_res    <= alu_res_ex;
            ex_mem_write_data <= fwd_val_b;
            ex_mem_pc_plus4   <= id_ex_pc_plus4;
            ex_mem_imm        <= id_ex_imm;
        end
    end

    // =========================================================================
    // STAGE 4: MEMORY ACCESS (MEM)
    // =========================================================================
    assign dmem_mem_read  = ex_mem_mem_read;
    assign dmem_mem_write = ex_mem_mem_write;
    assign dmem_funct3    = ex_mem_funct3;
    assign dmem_addr      = ex_mem_alu_res;
    assign dmem_wdata     = ex_mem_write_data;

    // =========================================================================
    // MEM / WB PIPELINE REGISTER
    // =========================================================================
    reg         mem_wb_valid;
    reg  [1:0]  mem_wb_wb_sel;
    reg  [31:0] mem_wb_pc, mem_wb_alu_res, mem_wb_dmem_data, mem_wb_pc_plus4, mem_wb_imm;

    always @(posedge clk or posedge rst) begin
        if (rst || flush_recover) begin
            mem_wb_valid     <= 1'b0;
            mem_wb_reg_write <= 1'b0;
            mem_wb_wb_sel    <= 2'b00;
            mem_wb_rd        <= 5'd0;
            mem_wb_pc        <= 32'b0;
            mem_wb_alu_res   <= 32'b0;
            mem_wb_dmem_data <= 32'b0;
            mem_wb_pc_plus4  <= 32'b0;
            mem_wb_imm       <= 32'b0;
        end else begin
            mem_wb_valid     <= ex_mem_valid;
            mem_wb_reg_write <= ex_mem_reg_write;
            mem_wb_wb_sel    <= ex_mem_wb_sel;
            mem_wb_rd        <= ex_mem_rd;
            mem_wb_pc        <= ex_mem_pc;
            mem_wb_alu_res   <= ex_mem_alu_res;
            mem_wb_dmem_data <= dmem_rdata;
            mem_wb_pc_plus4  <= ex_mem_pc_plus4;
            mem_wb_imm       <= ex_mem_imm;
        end
    end

    // =========================================================================
    // STAGE 5: WRITE BACK (WB)
    // =========================================================================
    assign wb_data = (mem_wb_wb_sel == 2'b00) ? mem_wb_alu_res   :
                     (mem_wb_wb_sel == 2'b01) ? mem_wb_dmem_data :
                     (mem_wb_wb_sel == 2'b10) ? mem_wb_pc_plus4  :
                                                mem_wb_imm;

    assign wb_commit_valid = mem_wb_valid;
    assign wb_commit_pc    = mem_wb_pc;
    assign wb_commit_we    = mem_wb_reg_write;
    assign wb_commit_rd    = mem_wb_rd;
    assign wb_commit_wdata = wb_data;

    // Hazard Detection Unit
    hazard_unit u_hazard (
        .if_id_rs1(rs1_id), .if_id_rs2(rs2_id),
        .id_ex_rd(id_ex_rd), .id_ex_mem_read(id_ex_mem_read),
        .pc_src_taken(pc_src_taken_ex),
        .stall_if(stall_if), .stall_id(stall_id),
        .flush_id(flush_id), .flush_ex(flush_ex)
    );

endmodule